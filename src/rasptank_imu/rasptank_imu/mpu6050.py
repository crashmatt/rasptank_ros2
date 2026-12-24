"""
MPU6050 Gyroscope / Accelerometer I2C driver.

Adapted from m-rtijn/mpu6050 (MIT License) for ROS2 and pigpio.
Original: https://github.com/m-rtijn/mpu6050
Modified by: crashmatt
"""

import numpy as np
import time


class MPU6050:
    """MPU6050 sensor interface via pigpio I2C."""

    # Gravitational acceleration
    GRAVITY_MS2 = 9.80665

    # Accelerometer scale modifiers
    ACCEL_SCALE_MODIFIER_2G = 1 / 16384.0
    ACCEL_SCALE_MODIFIER_4G = 1 / 8192.0
    ACCEL_SCALE_MODIFIER_8G = 1 / 4096.0
    ACCEL_SCALE_MODIFIER_16G = 1 / 2048.0

    ACCEL_SCALE_MODIFIER_DICT = {
        0x00: ACCEL_SCALE_MODIFIER_2G,
        0x08: ACCEL_SCALE_MODIFIER_4G,
        0x10: ACCEL_SCALE_MODIFIER_8G,
        0x18: ACCEL_SCALE_MODIFIER_16G,
    }

    ACCEL_SCALE_DICT = {
        0x00: 2,
        0x08: 4,
        0x10: 8,
        0x18: 16,
    }

    # Range constants
    ACCEL_RANGE_2G = 0x00
    ACCEL_RANGE_4G = 0x08
    ACCEL_RANGE_8G = 0x10
    ACCEL_RANGE_16G = 0x18

    # Gyroscope scale modifiers
    GYRO_SCALE_MODIFIER_250DEG = 1 / 131.0
    GYRO_SCALE_MODIFIER_500DEG = 1 / 65.5
    GYRO_SCALE_MODIFIER_1000DEG = 1 / 32.8
    GYRO_SCALE_MODIFIER_2000DEG = 1 / 16.4

    GYRO_SCALE_MODIFIER_DICT = {
        0x00: GYRO_SCALE_MODIFIER_250DEG,
        0x08: GYRO_SCALE_MODIFIER_500DEG,
        0x10: GYRO_SCALE_MODIFIER_1000DEG,
        0x18: GYRO_SCALE_MODIFIER_2000DEG,
    }

    GYRO_SCALE_DICT = {
        0x00: 250,
        0x08: 500,
        0x10: 1000,
        0x18: 2000,
    }

    # Range constants
    GYRO_RANGE_250DEG = 0x00
    GYRO_RANGE_500DEG = 0x08
    GYRO_RANGE_1000DEG = 0x10
    GYRO_RANGE_2000DEG = 0x18

    # Sensor filter bandwidth
    FILTER_BW_256 = 0x00
    FILTER_BW_188 = 0x01
    FILTER_BW_98 = 0x02
    FILTER_BW_42 = 0x03
    FILTER_BW_20 = 0x04
    FILTER_BW_10 = 0x05
    FILTER_BW_5 = 0x06

    # Register addresses
    PWR_MGMT_1 = 0x6B
    PWR_MGMT_2 = 0x6C
    ACCEL_XOUT0 = 0x3B
    ACCEL_YOUT0 = 0x3D
    ACCEL_ZOUT0 = 0x3F
    TEMP_OUT0 = 0x41
    GYRO_XOUT0 = 0x43
    GYRO_YOUT0 = 0x45
    GYRO_ZOUT0 = 0x47
    ACCEL_CONFIG = 0x1C
    GYRO_CONFIG = 0x1B
    MPU_CONFIG = 0x1A

    def __init__(self, pi, address=0x68, bus=1):
        """Initialize MPU6050 sensor over I2C.

        Args:
            pi: pigpio.pi instance
            address: I2C address (default 0x68)
            bus: I2C bus number (default 1)
        """
        self.pi = pi
        self.dev_handle = pi.i2c_open(bus, address)

        # Wake up the sensor
        self.pi.i2c_write_byte_data(self.dev_handle, self.PWR_MGMT_1, 0x00)

        # Read current range settings
        self.gyro_range_raw = self.read_gyro_range(raw=True)
        self.accel_range_raw = self.read_accel_range(raw=True)

    def read_i2c_word(self, register):
        """Read two I2C registers and combine them (big-endian 16-bit).

        Args:
            register: Register address to read from

        Returns:
            Combined 16-bit value (signed)
        """
        count, data = self.pi.i2c_read_i2c_block_data(self.dev_handle, register, 2)
        if count != 2:
            raise Exception(f"MPU6050 - Failed to read two bytes from I2C register {register:#x}")

        high = data[0]
        low = data[1]
        value = (high << 8) + low

        # Handle signed values
        if value >= 0x8000:
            return -((65535 - value) + 1)
        return value

    def read_i2c_words(self, register, count):
        """Read multiple I2C words (count * 2 bytes).

        Args:
            register: Starting register address
            count: Number of 16-bit words to read

        Returns:
            List of signed 16-bit values
        """
        byte_count = count * 2
        read_count, data = self.pi.i2c_read_i2c_block_data(self.dev_handle, register, byte_count)
        if read_count != byte_count:
            raise Exception(f"MPU6050 - Failed to read {count} words from I2C register {register:#x}")

        values = []
        for i in range(count):
            high = data[2 * i]
            low = data[2 * i + 1]
            value = (high << 8) + low

            if value >= 0x8000:
                value = -((65535 - value) + 1)

            values.append(value)
        return values

    def set_accel_range(self, accel_range):
        """Set the accelerometer range.

        Args:
            accel_range: One of ACCEL_RANGE_*G constants
        """
        self.pi.i2c_write_byte_data(self.dev_handle, self.ACCEL_CONFIG, 0x00)
        self.pi.i2c_write_byte_data(self.dev_handle, self.ACCEL_CONFIG, accel_range)
        self.accel_range_raw = accel_range

    def read_accel_range(self, raw=False):
        """Read the accelerometer range setting.

        Args:
            raw: If True, return raw register value; if False, return scale (2/4/8/16)

        Returns:
            Raw register value or scale value
        """
        raw_data = self.pi.i2c_read_byte_data(self.dev_handle, self.ACCEL_CONFIG)
        if raw:
            return raw_data
        return self.ACCEL_SCALE_DICT.get(raw_data, -1)

    def set_gyro_range(self, gyro_range):
        """Set the gyroscope range.

        Args:
            gyro_range: One of GYRO_RANGE_*DEG constants
        """
        self.pi.i2c_write_byte_data(self.dev_handle, self.GYRO_CONFIG, 0x00)
        self.pi.i2c_write_byte_data(self.dev_handle, self.GYRO_CONFIG, gyro_range)
        self.gyro_range_raw = gyro_range

    def read_gyro_range(self, raw=False):
        """Read the gyroscope range setting.

        Args:
            raw: If True, return raw register value; if False, return scale (250/500/1000/2000)

        Returns:
            Raw register value or scale value
        """
        raw_data = self.pi.i2c_read_byte_data(self.dev_handle, self.GYRO_CONFIG)
        if raw:
            return raw_data
        return self.GYRO_SCALE_DICT.get(raw_data, -1)

    def set_filter_range(self, filter_range=None):
        """Set the digital low-pass filter bandwidth.

        Args:
            filter_range: One of FILTER_BW_* constants (default FILTER_BW_42)
        """
        if filter_range is None:
            filter_range = self.FILTER_BW_42

        # Preserve EXT_SYNC_SET bits [3:5]
        ext_sync_set = self.pi.i2c_read_byte_data(self.dev_handle, self.MPU_CONFIG) & 0b00111000
        self.pi.i2c_write_byte_data(self.dev_handle, self.MPU_CONFIG, ext_sync_set | filter_range)

    def get_temp(self):
        """Read temperature from onboard sensor.

        Returns:
            Temperature in Celsius
        """
        raw_temp = self.pi.i2c_read_byte_data(self.dev_handle, self.TEMP_OUT0)
        return (raw_temp / 340.0) + 36.53

    def get_accel_data(self, g=False):
        """Read accelerometer data.

        Args:
            g: If True, return in g; if False, return in m/s^2

        Returns:
            Dict with 'x', 'y', 'z' (and 'tstamp')
        """
        accel_raw = self.read_i2c_words(self.ACCEL_XOUT0, 3)
        accel_scale = self.ACCEL_SCALE_MODIFIER_DICT[self.accel_range_raw]
        accel_data = np.array(accel_raw) * accel_scale

        if not g:
            accel_data = accel_data * self.GRAVITY_MS2

        return {
            "x": float(accel_data[0]),
            "y": float(accel_data[1]),
            "z": float(accel_data[2]),
            "tstamp": time.time(),
        }

    def get_gyro_data(self):
        """Read gyroscope data.

        Returns:
            Dict with 'x', 'y', 'z' (and 'tstamp')
        """
        gyro_raw = self.read_i2c_words(self.GYRO_XOUT0, 3)
        gyro_scale = self.GYRO_SCALE_MODIFIER_DICT[self.gyro_range_raw]
        gyro_data = np.array(gyro_raw) * gyro_scale

        return {
            "x": float(gyro_data[0]),
            "y": float(gyro_data[1]),
            "z": float(gyro_data[2]),
            "tstamp": time.time(),
        }

    def get_all_data(self, accel_g=True):
        """Read all sensor data at once (more efficient).

        Args:
            accel_g: If True, return accel in g; if False, in m/s^2

        Returns:
            Dict with 'accel', 'gyro', 'temp', 'accel_rng', 'gyro_rng', 'tstamp'
        """
        word_data = self.read_i2c_words(self.ACCEL_XOUT0, 7)

        # Accel data (first 3 words)
        accel_raw = np.array(word_data[0:3])
        accel_scale = self.ACCEL_SCALE_MODIFIER_DICT[self.accel_range_raw]
        accel_data = accel_raw * accel_scale
        if not accel_g:
            accel_data = accel_data * self.GRAVITY_MS2

        # Temperature (5th word)
        raw_temp = word_data[3]
        temp = (raw_temp / 340.0) + 36.53

        # Gyro data (last 3 words)
        gyro_raw = np.array(word_data[4:7])
        gyro_scale = self.GYRO_SCALE_MODIFIER_DICT[self.gyro_range_raw]
        gyro_data = gyro_raw * gyro_scale

        return {
            "tstamp": time.time(),
            "accel": accel_data.tolist(),
            "gyro": gyro_data.tolist(),
            "temp": float(temp),
            "accel_rng": self.ACCEL_SCALE_DICT[self.accel_range_raw],
            "gyro_rng": self.GYRO_SCALE_DICT[self.gyro_range_raw],
        }

    def close(self):
        """Close I2C connection."""
        if self.pi and self.dev_handle is not None:
            self.pi.i2c_close(self.dev_handle)
