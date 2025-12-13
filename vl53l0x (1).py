import time

VL53L0X_ADDR = 0x29


class VL53L0X:
    def __init__(self, i2c, address=VL53L0X_ADDR):
        self.i2c = i2c
        self.address = address

        # Check sensor presence
        devices = i2c.scan()
        if address not in devices:
            raise OSError(f"VL53L0X not found at {hex(address)}. Found: {[hex(d) for d in devices]}")

        # Verify model ID
        model_id = self._read_reg(0xC0)
        if model_id != 0xEE:
            raise OSError(f"Wrong model ID: 0x{model_id:02X}, expected 0xEE")

        # Basic initialization
        self._write_reg(0x88, 0x00)
        self._write_reg(0x80, 0x01)
        self._write_reg(0xFF, 0x01)
        self._write_reg(0x00, 0x00)
        self.stop_variable = self._read_reg(0x91)
        self._write_reg(0x00, 0x01)
        self._write_reg(0xFF, 0x00)
        self._write_reg(0x80, 0x00)

        print("VL53L0X initialized")

    def _write_reg(self, register, value):
        self.i2c.writeto_mem(self.address, register, bytes([value]))

    def _read_reg(self, register):
        return self.i2c.readfrom_mem(self.address, register, 1)[0]

    def start(self):
        """Start sensor (placeholder for compatibility)"""
        pass

    def read(self):
        """Single shot measurement. Returns distance in mm or None if invalid."""
        # Trigger single measurement
        self._write_reg(0x00, 0x01)

        # Wait for measurement to complete
        time.sleep_ms(50)

        # Read result
        data = self.i2c.readfrom_mem(self.address, 0x14, 12)
        status = data[0]
        distance = (data[10] << 8) | data[11]

        # Check for valid reading
        if distance > 20 and distance < 8000:
            return distance

        return None

    def read_mm(self):
        """Returns distance in mm, or -1 if no valid reading"""
        d = self.read()
        return d if d is not None else -1

    def stop(self):
        """Stop measurement"""
        self._write_reg(0x00, 0x00)