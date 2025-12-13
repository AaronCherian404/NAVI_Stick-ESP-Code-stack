from machine import I2C, Pin
from MPU6050 import MPU6050

# ESP32 Default I2C Pins
I2C_SDA_PIN = 21
I2C_SCL_PIN = 22

def init_sensor():
    # 1. Setup the I2C connection (Hardware I2C 0)
    i2c = I2C(0, scl=Pin(I2C_SCL_PIN), sda=Pin(I2C_SDA_PIN), freq=400000)
    
    # 2. Initialize the sensor
    # The Lezgend driver takes the i2c object directly
    sensor = MPU6050(i2c)
    
    # Optional: Wake it up (some versions of this driver need it)
    # sensor.wake() 
    
    return sensor

def read_accel_g(sensor):
    # read_accel_data(g=True) returns accel in g-force
    data = sensor.read_accel_data(g=True)
    return {
        "ax": data["x"],
        "ay": data["y"],
        "az": data["z"]
    }

def read_gyro_dps(sensor):
    # read_gyro_data() returns gyro in degrees per second
    data = sensor.read_gyro_data()
    return {
        "gx": data["x"],
        "gy": data["y"],
        "gz": data["z"]
    }