import time
import math
import gc
import esp
import network
import machine
import ujson as json

from machine import Pin, PWM, I2C, UART
from umqttsimple import MQTTClient
from imu_data import init_sensor, read_accel_g, read_gyro_dps
import vl53l0x

esp.osdebug(None)
gc.collect()


# --- Wi-Fi ---
SSID = "Columbia University"
PASSWORD = ""  # put password if needed


AWS_ENDPOINT = "a3ek4nc9h6bz8z-ats.iot.us-east-2.amazonaws.com"
AWS_PORT = 8883
DEVICE_ID = "NaviCane"
MQTT_TOPIC = "device/NaviCane/data"
ALERT_TOPIC = "device/NaviCane/alerts"
CA_CERT = "/AmazonRootCA1.pem"
CLIENT_CERT = "/40f2d0164b8d7ed3c839ca1e681d71f0eca3534e01a7a2e79c546492bd260686-certificate.pem.crt"
CLIENT_KEY = "/40f2d0164b8d7ed3c839ca1e681d71f0eca3534e01a7a2e79c546492bd260686-private.pem.key"

VIBRATION_PIN = 32  # from pothole file

# --- VL53L0X ToF I2C ---
I2C_SDA = 22
I2C_SCL = 20

# --- TF-Luna UART ---
TF_UART_NUM = 1
TF_TX_PIN = 8
TF_RX_PIN = 7
TF_BAUD = 115200

SERVO_PIN = 12
BUZZER_PIN = 13



# Fall detection thresholds
FALL_ACCEL_THRESHOLD_G = 2.5
FALL_GYRO_THRESHOLD_DPS = 300
FALL_COOLDOWN_SECONDS = 1

# Publish intervals
IMU_PUBLISH_PERIOD_MS = 500

# TF-Luna sweep config
CENTER_ANGLE = 125
OFFSET_ANGLE = 45
SERVO_SETTLE_MS = 300  # time after moving before reading
TF_SWEEP_PERIOD_MS = 1200  # how often to do a full 3-angle scan


LIDAR_MIN_CM = 50
LIDAR_WARN_CM = 150

# VL53L0X pothole config
POTHOLE_THRESHOLD_MM = 150
POTHOLE_CONFIRM_SAMPLES = 2
POTHOLE_COOLDOWN_MS = 800

# VL53L0X reading filter
TOF_MIN_MM = 30
TOF_MAX_MM = 2000


# Helpers: Piezo

class ToneBuzzer:
    def __init__(self, pin):
        self.pwm = PWM(Pin(pin))
        self.pwm.freq(2000)
        self.off()

    def on(self, freq=2000, duty_u16=2000):
        try:
            self.pwm.freq(int(freq))
        except Exception:
            pass
        self.pwm.duty_u16(int(duty_u16))

    def off(self):
        self.pwm.duty_u16(0)

    def beep(self, freq=2000, ms=150, duty_u16=2000):
        self.on(freq=freq, duty_u16=duty_u16)
        time.sleep_ms(ms)
        self.off()




# Wi-Fi + AWS IoT MQTT
def wifi_connect():
    print("Connecting to Wi-Fi:", SSID)
    sta = network.WLAN(network.STA_IF)
    sta.active(True)
    sta.connect(SSID, PASSWORD)

    timeout = 20
    while not sta.isconnected() and timeout > 0:
        time.sleep(0.5)
        timeout -= 1

    if not sta.isconnected():
        print("Wi-Fi failed, rebooting.")
        machine.reset()

    print("Wi-Fi connected. IP:", sta.ifconfig()[0])
    return sta


def mqtt_publish(client, topic, message):
    try:
        if isinstance(message, dict):
            message = json.dumps(message)
        if isinstance(message, str):
            message = message.encode("utf-8")
        client.publish(topic, message)
        return True
    except Exception as e:
        print("Publish error:", e)
        return False


def mqtt_connect():
    ssl_params = {"key": CLIENT_KEY, "cert": CLIENT_CERT, "server_side": False}
    try:
        print("Connecting to AWS IoT:", AWS_ENDPOINT)
        client = MQTTClient(
            client_id=DEVICE_ID,
            server=AWS_ENDPOINT,
            port=AWS_PORT,
            keepalive=60,
            ssl=True,
            ssl_params=ssl_params
        )
        client.connect()
        print("MQTT connected.")
        return client
    except Exception as e:
        print("MQTT connect error:", e)
        return None


# IMU + Fall detect

class IMUService:
    def __init__(self):
        self.sensor = init_sensor()
        self.last_fall_time = 0
        self.counter = 0

    def step(self):
        accel = read_accel_g(self.sensor)
        gyro = read_gyro_dps(self.sensor)

        accel_norm = math.sqrt(accel["ax"]**2 + accel["ay"]**2 + accel["az"]**2)
        gyro_norm = math.sqrt(gyro["gx"]**2 + gyro["gy"]**2 + gyro["gz"]**2)

        now = time.time()
        fall_detected = False
        fall_reason = None

        if (accel_norm >= FALL_ACCEL_THRESHOLD_G or gyro_norm >= FALL_GYRO_THRESHOLD_DPS):
            if (now - self.last_fall_time) >= FALL_COOLDOWN_SECONDS:
                fall_detected = True
                fall_reason = "accel" if accel_norm >= FALL_ACCEL_THRESHOLD_G else "gyro"
                self.last_fall_time = now

        payload = {
            "device_id": DEVICE_ID,
            "timestamp": int(now),
            "accel": {
                "ax": round(accel["ax"], 3),
                "ay": round(accel["ay"], 3),
                "az": round(accel["az"], 3),
                "norm_g": round(accel_norm, 3),
            },
            "gyro": {
                "gx": round(gyro["gx"], 3),
                "gy": round(gyro["gy"], 3),
                "gz": round(gyro["gz"], 3),
                "norm_dps": round(gyro_norm, 1),
            },
            "fall": {
                "detected": fall_detected,
                "reason": fall_reason,
                "accel_norm_g": round(accel_norm, 3),
                "gyro_norm_dps": round(gyro_norm, 1),
            }
        }

        self.counter += 1
        return payload, fall_detected, fall_reason



# VL53L0X Pothole detector


class PotholeDetector:
    def __init__(self, buzzer: ToneBuzzer):
        self.buzzer = buzzer

        self.i2c = I2C(0, scl=Pin(I2C_SCL), sda=Pin(I2C_SDA))
        time.sleep_ms(100)

        devices = self.i2c.scan()
        print("I2C devices:", [hex(d) for d in devices])

        self.tof = None
        if 0x29 in devices:
            try:
                self.tof = vl53l0x.VL53L0X(self.i2c)
                print("VL53L0X ready at 0x29")
            except Exception as e:
                print("VL53L0X init failed:", e)
        else:
            print("No VL53L0X at 0x29. Check SDA/SCL pins and power.")

        self.readings = []
        self.buffer_size = 3

        self.baseline = None
        self.pothole_count = 0
        self.last_alert_ms = 0

        self.calibrate()

    def read_average_mm(self):
        if not self.tof:
            return None
        try:
            d = self.tof.read()
            if d and (TOF_MIN_MM < d < TOF_MAX_MM):
                self.readings.append(d)
                if len(self.readings) > self.buffer_size:
                    self.readings.pop(0)
                if len(self.readings) >= 2:
                    return sum(self.readings) // len(self.readings)
        except Exception:
            pass
        return None

    def calibrate(self):
        if not self.tof:
            self.baseline = 300
            return

        print("Calibrating pothole baseline...")
        samples = []
        for _ in range(20):
            try:
                d = self.tof.read()
                if d and 50 < d < 800:
                    samples.append(d)
            except Exception:
                pass
            time.sleep_ms(150)

        if len(samples) >= 10:
            samples.sort()
            self.baseline = samples[len(samples) // 2]
        else:
            self.baseline = 300

        print("Pothole baseline:", self.baseline, "mm",
              "| threshold:", self.baseline + POTHOLE_THRESHOLD_MM, "mm")

    def is_pothole(self, mm):
        if mm is None or self.baseline is None:
            return False
        if mm > (self.baseline + POTHOLE_THRESHOLD_MM):
            self.pothole_count += 1
            if self.pothole_count >= POTHOLE_CONFIRM_SAMPLES:
                return True
        else:
            self.pothole_count = 0
        return False

    def alert(self):
        now = time.ticks_ms()
        if time.ticks_diff(now, self.last_alert_ms) < POTHOLE_COOLDOWN_MS:
            return
        self.last_alert_ms = now

        # 3 fast pulses + vibration
        for _ in range(3):
            self.buzzer.on(freq=3000, duty_u16=4000)
            time.sleep_ms(100)
            self.buzzer.off()
            self.vibrator.off()
            time.sleep_ms(50)

    def step(self):
        mm = self.read_average_mm()
        pothole = False
        if mm is not None and self.baseline is not None:
            pothole = self.is_pothole(mm)
            if pothole:
                self.alert()
        return mm, pothole



# TF-Luna + Servo scanner


class TFLunaScanner:
    HEADER = 0x59
    FRAME_LEN = 9

    def __init__(self, buzzer: ToneBuzzer):
        self.buzzer = buzzer
        self.uart = UART(TF_UART_NUM, baudrate=TF_BAUD, tx=Pin(TF_TX_PIN), rx=Pin(TF_RX_PIN))

        self.servo = PWM(Pin(SERVO_PIN))
        self.servo.freq(50)

        self.angles = [CENTER_ANGLE, CENTER_ANGLE + OFFSET_ANGLE, CENTER_ANGLE - OFFSET_ANGLE]
        self.angle_idx = 0

    def set_angle(self, angle):
        min_us = 500
        max_us = 2500
        pulse_us = min_us + (max_us - min_us) * angle / 180
        duty_u16 = int(pulse_us * 65535 / 20000)  # 20ms period
        self.servo.duty_u16(duty_u16)

    def read_frame(self):
        # find first header
        while True:
            b = self.uart.read(1)
            if not b:
                return None
            if b[0] == self.HEADER:
                break

        b2 = self.uart.read(1)
        if not b2 or b2[0] != self.HEADER:
            return None

        rest = self.uart.read(self.FRAME_LEN - 2)
        if not rest or len(rest) != self.FRAME_LEN - 2:
            return None

        frame = bytes([self.HEADER, self.HEADER]) + rest

        # checksum
        if (sum(frame[:8]) & 0xFF) != frame[8]:
            return None
        return frame

    def parse_frame(frame):
        dist_cm = frame[2] | (frame[3] << 8)
        strength = frame[4] | (frame[5] << 8)
        temp_raw = frame[6] | (frame[7] << 8)
        temp_c = temp_raw / 8.0 - 256.0
        return dist_cm, strength, temp_c

    def read_distance_cm(self, tries=8):
        # try a few times quickly to get a valid frame
        for _ in range(tries):
            f = self.read_frame()
            if f:
                dist_cm, strength, temp_c = self.parse_frame(f)
                if dist_cm and dist_cm != 0:
                    return dist_cm, strength, temp_c
            time.sleep_ms(5)
        return None, None, None

    def proximity_tone(self, dist_cm):
        # Your original logic: <100cm high, <200cm mild, else off
        if dist_cm is None:
            self.buzzer.off()
            return
        if dist_cm < 100:
            self.buzzer.on(freq=3000, duty_u16=2500)
            time.sleep_ms(150)
            self.buzzer.off()
        else:
            self.buzzer.off()

    def step(self):
        # Move to next angle, read, buzz if close
        angle = self.angles[self.angle_idx]
        self.set_angle(angle)
        time.sleep_ms(SERVO_SETTLE_MS)

        dist_cm, strength, temp_c = self.read_distance_cm()

        # optional warn band similar to your old checks
        if dist_cm is not None and (LIDAR_MIN_CM < dist_cm < LIDAR_WARN_CM):
            self.proximity_tone(dist_cm)

        self.angle_idx = (self.angle_idx + 1) % len(self.angles)

        return angle, dist_cm, strength, temp_c


def main():

    wifi_connect()
    gc.collect()

    buzzer = ToneBuzzer(BUZZER_PIN)

    # Init services
    print("Initializing IMU...")
    imu = IMUService()
    print("IMU OK")

    print("Initializing MQTT...")
    mqtt = mqtt_connect()
    if not mqtt:
        print("MQTT failed, stopping.")
        return

    print("Initializing VL53L0X pothole...")
    pothole = PotholeDetector(buzzer=buzzer)

    print("Initializing TF-Luna + servo...")
    tf = TFLunaScanner(buzzer=buzzer)

    # Timers
    last_imu_ms = time.ticks_ms()
    last_tf_sweep_ms = time.ticks_ms()
    last_tof_ms = time.ticks_ms()

    while True:
        try:
            now_ms = time.ticks_ms()

            # 2) IMU publish at fixed rate
            if time.ticks_diff(now_ms, last_imu_ms) >= IMU_PUBLISH_PERIOD_MS:
                last_imu_ms = now_ms
                payload, fall_detected, fall_reason = imu.step()

                if fall_detected:
                    alert_payload = {
                        "device_id": DEVICE_ID,
                        "timestamp": int(time.time()),
                        "type": "fall",
                        "reason": fall_reason,
                        "accel_norm_g": payload["fall"]["accel_norm_g"],
                        "gyro_norm_dps": payload["fall"]["gyro_norm_dps"]
                    }
                    mqtt_publish(mqtt, ALERT_TOPIC, alert_payload)

                mqtt_publish(mqtt, MQTT_TOPIC, payload)

            if time.ticks_diff(now_ms, last_tof_ms) >= 80:
                last_tof_ms = now_ms
                mm, is_hole = pothole.step()
                if mm is not None:
                    print("ToF:", mm, "mm", "POTHOLE" if is_hole else "")


            if time.ticks_diff(now_ms, last_tf_sweep_ms) >= (TF_SWEEP_PERIOD_MS // 3):
                last_tf_sweep_ms = now_ms
                angle, dist_cm, strength, temp_c = tf.step()
                print("TF-Luna @", angle, "deg:", dist_cm, "cm")

            time.sleep_ms(10)

        except KeyboardInterrupt:
            print("Stopping...")
            try:
                mqtt.disconnect()
            except Exception:
                pass
            buzzer.off()
            break

        except Exception as e:
            print("Main loop error:", e)
            time.sleep_ms(500)


if __name__ == "__main__":
    main()
