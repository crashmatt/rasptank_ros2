"""
IMU calibration and filtering.

Gyro bias estimation and acceleration settling detection.
Ported from pi_robot/tools/imu_calibration.py
"""

import numpy as np

try:
    from numpy_ringbuffer import RingBuffer
except ImportError:
    # Fallback simple circular buffer implementation
    class RingBuffer:
        """Simple circular buffer implementation."""
        def __init__(self, capacity, dtype):
            self.capacity = capacity
            self.dtype = dtype
            self.buffer = np.zeros(capacity, dtype=dtype)
            self.index = 0
            self.full = False

        def append(self, value):
            self.buffer[self.index] = value
            self.index = (self.index + 1) % self.capacity
            if self.index == 0:
                self.full = True

        def clear(self):
            self.buffer.fill(0)
            self.index = 0
            self.full = False

        def __iter__(self):
            if self.full:
                return iter(np.concatenate([self.buffer[self.index:], self.buffer[:self.index]]))
            return iter(self.buffer[:self.index])


class IMUCalibration:
    """Online gyro bias calibration and motion detection."""

    def __init__(self, gyro_buffer_size=50, gyro_threshold_dps=0.2, accel_threshold_g=0.1):
        """Initialize calibration.

        Args:
            gyro_buffer_size: Circular buffer size for gyro averaging
            gyro_threshold_dps: Gyro standard deviation threshold (deg/s)
            accel_threshold_g: Acceleration magnitude error threshold (g)
        """
        self.gyro_buffer_size = gyro_buffer_size
        self.gyro_threshold_dps = gyro_threshold_dps
        self.accel_threshold_g = accel_threshold_g

        # Gyro bias state
        self.gyro_biases = np.zeros(3)
        self.gyro_fifos = [RingBuffer(capacity=gyro_buffer_size, dtype=np.double) for _ in range(3)]

        # Accel calibration state
        self.accel_offsets = np.zeros(3)
        self.accel_gains = np.ones(3)

        # Settling state
        self.gyros_settled = False
        self.accel_settled = np.array([False, False, False])
        self.accel_earth_settled = False
        self.earth_gravity_magnitude_error = 0.0

    def update(self, accel_data, gyro_data):
        """Update calibration with new sensor data.

        Args:
            accel_data: [ax, ay, az] in g
            gyro_data: [gx, gy, gz] in deg/s

        Returns:
            Dict with calibrated data and settling info
        """
        accel = np.array(accel_data)
        gyro = np.array(gyro_data)

        # Update gyro buffers and calculate statistics
        for i in range(3):
            self.gyro_fifos[i].append(gyro[i])

        gyro_means = np.array([np.mean(self.gyro_fifos[i].buffer) for i in range(3)])
        gyro_stds = np.array([np.std(self.gyro_fifos[i].buffer) for i in range(3)])

        # Settling detection: low variance and near zero
        gyro_low_variance = gyro_stds < self.gyro_threshold_dps
        gyro_near_zero = np.abs(gyro_means) < 10.0  # deg/s
        self.gyros_settled = np.all(gyro_low_variance & gyro_near_zero)

        # Update gyro bias with exponential smoothing
        if self.gyros_settled:
            bias_update = (gyro_means - self.gyro_biases) * 0.1
            self.gyro_biases += bias_update

        # Apply calibration
        gyro_calibrated = gyro - self.gyro_biases

        # Accelerometer settling check: magnitude should be ~1.0g
        accel_magnitude = np.linalg.norm(accel)
        accel_magnitude_error = abs(accel_magnitude - 1.0)
        self.earth_gravity_magnitude_error = accel_magnitude_error

        # Per-axis settling
        self.accel_settled = (np.abs(accel) > 0.5)  # Not in free-fall

        # Earth gravity check
        accel_near_earth_unity = accel_magnitude_error < self.accel_threshold_g
        self.accel_earth_settled = np.all(self.accel_settled) and accel_near_earth_unity

        return {
            "gyro_calibrated": gyro_calibrated.tolist(),
            "gyro_biases": self.gyro_biases.tolist(),
            "accel_calibrated": accel.tolist(),
            "gyros_settled": bool(self.gyros_settled),
            "accel_earth_settled": bool(self.accel_earth_settled),
            "accel_magnitude_error": float(accel_magnitude_error),
        }

    def reset(self):
        """Reset calibration state."""
        self.gyro_biases = np.zeros(3)
        for fifo in self.gyro_fifos:
            fifo.clear()
        self.accel_offsets = np.zeros(3)
        self.accel_gains = np.ones(3)
        self.gyros_settled = False
        self.accel_settled = np.array([False, False, False])
        self.accel_earth_settled = False
        self.earth_gravity_magnitude_error = 0.0
