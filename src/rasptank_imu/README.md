# rasptank_imu

ROS2 IMU sensor driver for the Adeept RaspTank Pro MPU6050 inertial measurement unit.

## Features

- **Raw IMU Publisher** (`/imu/data_raw`): Unfiltered accelerometer and gyroscope measurements
- **Calibrated IMU Publisher** (`/imu/data`): Online gyro bias calibration and motion detection
- **Mock Mode**: Test without hardware
- **Configurable Ranges**: Flexible accelerometer, gyroscope, and filter settings
- **Online Calibration**: Tracks gyro bias and acceleration magnitude during operation

## Hardware

- **Sensor**: InvenSense MPU6050
- **I2C Address**: 0x68
- **I2C Bus**: /dev/i2c-1 (Raspberry Pi default)
- **Dependencies**: pigpio daemon (for hardware mode)

## Published Topics

### `/imu/data_raw` (sensor_msgs/Imu)
Raw sensor measurements without calibration:
- `linear_acceleration`: Raw accelerometer data (m/s²)
- `angular_velocity`: Raw gyroscope data (rad/s)
- `orientation_covariance[0]`: -1 (not provided)

### `/imu/data` (sensor_msgs/Imu)
Calibrated measurements with online bias adjustment:
- `linear_acceleration`: Accelerometer data (m/s²)
- `angular_velocity`: Gyro-biased gyroscope data (rad/s)
- Useful for downstream AHRS filters (e.g., imu_filter_madgwick)

## Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `frame_id` | string | `imu_link` | TF frame ID |
| `use_mock_hardware` | bool | `false` | Enable mock mode (no hardware needed) |
| `publish_rate` | double | `100.0` | Publication rate in Hz |
| `accel_range` | string | `4G` | Accelerometer range: 2G, 4G, 8G, or 16G |
| `gyro_range` | string | `500DEG` | Gyroscope range: 250DEG, 500DEG, 1000DEG, or 2000DEG |
| `filter_bandwidth` | string | `42Hz` | Digital LP filter: 256Hz, 188Hz, 98Hz, 42Hz, 20Hz, 10Hz, or 5Hz |

## Usage

### Launch with default settings (hardware mode)
```bash
ros2 launch rasptank_imu imu.launch.py
```

### Launch in mock mode (testing)
```bash
ros2 launch rasptank_imu imu.launch.py use_mock_hardware:=true
```

### Launch with custom parameters
```bash
ros2 launch rasptank_imu imu.launch.py \
  use_mock_hardware:=false \
  publish_rate:=200 \
  gyro_range:=1000DEG \
  filter_bandwidth:=98Hz
```

### View published data
```bash
# Raw data
ros2 topic echo /imu/data_raw

# Calibrated data
ros2 topic echo /imu/data

# Monitor topic rate
ros2 topic hz /imu/data
```

## Calibration

The node performs **online gyro bias calibration**:
- Maintains a circular buffer of gyro measurements
- Detects when the sensor is settled (low variance, near-zero readings)
- Gradually adjusts bias estimates using exponential smoothing (10% update rate)
- Provides settling flags for downstream processing

The calibration state is available in the debug log output every 100 samples.

## Hardware Setup (Raspberry Pi)

1. Enable I2C in `/boot/firmware/config.txt`:
   ```
   dtparam=i2c_arm=on
   ```

2. Install pigpio daemon:
   ```bash
   sudo apt install pigpio python3-pigpio
   sudo systemctl start pigpiod
   sudo systemctl enable pigpiod
   ```

3. Set up I2C user permissions:
   ```bash
   sudo usermod -aG i2c $USER
   ```

## Integration with Other Nodes

### AHRS Filter (Madgwick)
Downstream node consuming calibrated IMU data:
```bash
ros2 launch imu_filter_madgwick imu_filter.launch.py \
  _imu_topic:=/imu/data
```

### Robot Localization (EKF)
For odometry fusion with optical flow:
```yaml
imu0: /imu/data
```

## Troubleshooting

### "pigpio daemon not running"
```bash
sudo systemctl start pigpiod
```

### I2C device not found
Check if sensor is detected:
```bash
i2cdetect -y 1
```
Should show `68` at the MPU6050 address.

### Mock mode data looks wrong
Mock mode generates a rotating gravity vector for testing. Actual sensor data will be different.

## Development

### Run tests
```bash
colcon test --packages-select rasptank_imu
```

### View node logs
```bash
ros2 node info /imu_node
ros2 service call /imu_node/get_logger_level
```

## References

- [MPU6050 Datasheet](https://www.invensense.com/products/motion-tracking/6-axis/mpu-6050/)
- [ROS2 Sensor Messages](https://github.com/ros2/common_interfaces/blob/master/sensor_msgs/msg/Imu.msg)
- [pigpio Documentation](http://abyz.me.uk/rpi/pigpio/)

## License

MIT License - See LICENSE file for details
