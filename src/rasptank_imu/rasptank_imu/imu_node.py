#!/usr/bin/env python3
"""
ROS2 IMU node for Adeept RaspTank Pro MPU6050 sensor.

Publishes:
  - /imu/data_raw (sensor_msgs/Imu) - Raw IMU measurements
  - /imu/data (sensor_msgs/Imu) - Calibrated IMU measurements

Supports both real hardware (via pigpio) and mock mode for testing.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import Header
import numpy as np
import time

from .mpu6050 import MPU6050
from .imu_calibration import IMUCalibration


class IMUNode(Node):
    """ROS2 node for MPU6050 IMU sensor."""

    def __init__(self):
        super().__init__("imu_node")

        # Declare parameters
        self.declare_parameter("frame_id", "imu_link")
        self.declare_parameter("use_mock_hardware", False)
        self.declare_parameter("publish_rate", 100.0)
        self.declare_parameter("accel_range", "4G")
        self.declare_parameter("gyro_range", "500DEG")
        self.declare_parameter("filter_bandwidth", "42Hz")

        # Get parameters
        self.frame_id = self.get_parameter("frame_id").value
        self.use_mock_hardware = self.get_parameter("use_mock_hardware").value
        publish_rate = self.get_parameter("publish_rate").value
        accel_range = self.get_parameter("accel_range").value
        gyro_range = self.get_parameter("gyro_range").value
        filter_bw = self.get_parameter("filter_bandwidth").value

        # Initialize sensor
        self.sensor = None
        self.accel_cov = 0.0  # Will be set based on range
        self.gyro_cov = 0.0

        if not self.use_mock_hardware:
            try:
                import pigpio

                self.pi = pigpio.pi()
                if not self.pi.connected:
                    raise RuntimeError("pigpio daemon not running")

                self.sensor = MPU6050(self.pi)

                # Configure sensor ranges
                accel_map = {
                    "2G": MPU6050.ACCEL_RANGE_2G,
                    "4G": MPU6050.ACCEL_RANGE_4G,
                    "8G": MPU6050.ACCEL_RANGE_8G,
                    "16G": MPU6050.ACCEL_RANGE_16G,
                }
                gyro_map = {
                    "250DEG": MPU6050.GYRO_RANGE_250DEG,
                    "500DEG": MPU6050.GYRO_RANGE_500DEG,
                    "1000DEG": MPU6050.GYRO_RANGE_1000DEG,
                    "2000DEG": MPU6050.GYRO_RANGE_2000DEG,
                }
                filter_map = {
                    "256Hz": MPU6050.FILTER_BW_256,
                    "188Hz": MPU6050.FILTER_BW_188,
                    "98Hz": MPU6050.FILTER_BW_98,
                    "42Hz": MPU6050.FILTER_BW_42,
                    "20Hz": MPU6050.FILTER_BW_20,
                    "10Hz": MPU6050.FILTER_BW_10,
                    "5Hz": MPU6050.FILTER_BW_5,
                }

                self.sensor.set_accel_range(accel_map.get(accel_range, MPU6050.ACCEL_RANGE_4G))
                self.sensor.set_gyro_range(gyro_map.get(gyro_range, MPU6050.GYRO_RANGE_500DEG))
                self.sensor.set_filter_range(filter_map.get(filter_bw, MPU6050.FILTER_BW_42))

                self.accel_cov = (4.0 / 32768.0) ** 2  # Approximate for 4G range
                self.gyro_cov = (500.0 / 32768.0 * np.pi / 180.0) ** 2  # Approximate for 500 DPS

                self.get_logger().info(
                    f"MPU6050 initialized: accel_range={accel_range}, "
                    f"gyro_range={gyro_range}, filter={filter_bw}"
                )
            except Exception as e:
                self.get_logger().error(f"Failed to initialize hardware: {e}")
                self.get_logger().info("Falling back to mock mode")
                self.use_mock_hardware = True

        if self.use_mock_hardware:
            self.get_logger().info("Running in mock mode (no hardware)")
            self.mock_time = time.time()
            self.mock_sequence = 0

        # Initialize calibration
        self.calibration = IMUCalibration()

        # Create publishers with appropriate QoS
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.pub_raw = self.create_publisher(Imu, "imu/data_raw", qos)
        self.pub_calibrated = self.create_publisher(Imu, "imu/data", qos)

        # Create timer
        timer_period = 1.0 / publish_rate
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.seq = 0

    def timer_callback(self):
        """Timer callback to publish IMU data."""
        try:
            if self.use_mock_hardware:
                accel_data, gyro_data, temp = self._get_mock_data()
            else:
                data = self.sensor.get_all_data()
                accel_data = data["accel"]
                gyro_data = data["gyro"]
                temp = data["temp"]

            # Convert to m/s^2 and rad/s
            accel_ms2 = np.array(accel_data) * 9.80665
            gyro_rads = np.array(gyro_data) * np.pi / 180.0

            # Update calibration
            cal_result = self.calibration.update(accel_data, gyro_data)

            # Publish raw message
            msg_raw = self._make_imu_message(accel_ms2, gyro_rads)
            self.pub_raw.publish(msg_raw)

            # Publish calibrated message
            accel_cal = np.array(cal_result["accel_calibrated"]) * 9.80665
            gyro_cal = np.array(cal_result["gyro_calibrated"]) * np.pi / 180.0
            msg_cal = self._make_imu_message(accel_cal, gyro_cal)
            self.pub_calibrated.publish(msg_cal)

            if self.seq % 100 == 0:
                self.get_logger().debug(
                    f"Accel: {accel_data}, Gyro: {gyro_data}, Temp: {temp:.1f}°C, "
                    f"Settled: {cal_result['gyros_settled']}"
                )

            self.seq += 1

        except Exception as e:
            self.get_logger().error(f"Error in timer callback: {e}")

    def _make_imu_message(self, accel_ms2, gyro_rads):
        """Create an Imu message."""
        msg = Imu()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        # Accelerometer
        msg.linear_acceleration.x = float(accel_ms2[0])
        msg.linear_acceleration.y = float(accel_ms2[1])
        msg.linear_acceleration.z = float(accel_ms2[2])
        msg.linear_acceleration_covariance = [self.accel_cov] * 9

        # Gyroscope
        msg.angular_velocity.x = float(gyro_rads[0])
        msg.angular_velocity.y = float(gyro_rads[1])
        msg.angular_velocity.z = float(gyro_rads[2])
        msg.angular_velocity_covariance = [self.gyro_cov] * 9

        # Orientation is not provided (set to invalid)
        msg.orientation_covariance = [-1, 0, 0, 0, 0, 0, 0, 0, 0]

        return msg

    def _get_mock_data(self):
        """Generate mock IMU data for testing."""
        now = time.time()
        dt = now - self.mock_time
        self.mock_time = now

        # Simulate a slow rotation around Z axis
        t = now
        angle = t * 0.1  # Rotation rate
        angular_vel_z = 0.1  # rad/s

        # Gravity vector in body frame
        grav = 1.0
        accel_x = grav * np.sin(angle)
        accel_y = 0.0
        accel_z = grav * np.cos(angle)

        gyro_x = 0.0
        gyro_y = 0.0
        gyro_z = angular_vel_z * 180.0 / np.pi  # Convert to deg/s

        # Add small noise
        noise = 0.05
        accel_x += np.random.randn() * noise
        accel_y += np.random.randn() * noise
        accel_z += np.random.randn() * noise
        gyro_x += np.random.randn() * noise
        gyro_y += np.random.randn() * noise
        gyro_z += np.random.randn() * noise

        return [accel_x, accel_y, accel_z], [gyro_x, gyro_y, gyro_z], 25.0

    def destroy_node(self):
        """Clean up on shutdown."""
        if self.sensor is not None:
            self.sensor.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = IMUNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
