# IMU and position

How the motion sensor is mounted, configured and filtered, and how the robot estimates its position.

## The sensor

| Setting | Value |
|---|---|
| Chip | MPU6050 at `0x68`: 3-axis accelerometer and gyro, no compass |
| Accelerometer range | ±4 g |
| Gyro range | ±500° per second |
| Low-pass filter | 20 Hz, below half the reading rate so track vibration doesn't disturb the readings |
| Reading rate | 50 Hz |

The driver checks the chip at start-up and never replaces missing data with made-up values. After five failed
reads in a row (0.1 s), it reports an error.

## Mounting

**The chip faces backwards, and its board is slightly tilted.** Its own axes are x backwards, y to the right and z up.
The `imu_joint` in the robot model corrects for this:

| Angle | Value |
|---|---|
| Yaw | 180° |
| Pitch | -4.0° |
| Roll | -1.4° |

`/imu/data_raw` keeps the chip's own axes. Other programs use the `imu_link` frame to convert them.

This was measured on the robot by lifting the nose, lifting the left side and turning it left. **Measure it again if the
board is ever moved.** A quick check: turning the robot left must give a positive rate about z.

## Accelerometer calibration

`corrected = (measured - offset) × scale`

| Axis (chip) | Offset, m/s² | Scale |
|---|---|---|
| x | 0.42 | 1.0 |
| y | -0.12 | 1.0 |
| z | 0.32 | 1.0 |

The offsets are a first estimate from three poses, and the scales are not measured. With them, the robot at rest
reads -0.03, -0.01 and 9.79 m/s² in its own axes. The ideal is 0, 0 and 9.81. The README has the full procedure.

## Gyro bias

A gyro reads a small rotation even at rest: up to 3.6° per second on this one. `gyro_bias` learns this only when
**the tracks are stopped and the readings are steady** for a second, and holds it otherwise.

| Limit within one second | Value | Measured at rest |
|---|---|---|
| Gyro, largest minus smallest | 0.008 rad/s | Up to about 0.006 |
| Accelerometer, largest minus smallest | 0.15 m/s² | Up to about 0.09 |

- **Moving the robot by hand** doesn't upset the bias, and the turn is seen. The robot rolling on after a stop doesn't either.
- **A smooth, steady turn** also has steady readings. A reading more than 0.02 rad/s from the known bias is therefore
  ignored, unless it lasts 10 seconds.
- **After start-up**, keep the robot still for about 20 seconds. `/imu/data` stays empty until the first calibration.

The standard `imu_processors` package was used before. It checks only that the tracks are stopped. With a recording of
the robot being lifted and turned by hand, its bias was up to 0.75 rad/s wrong and it missed a 179° turn. The new one was
within 0.0004 rad/s and saw all of it.

The IMU starts only after the drive controller. Before this was fixed, the bias was counted as a real turn at
start-up, and the heading could be 2 to 5° off from the beginning.

## Processing chain

| Step | Topic | Program |
|---|---|---|
| Read the chip | `/imu/data_raw` | `Mpu6050Sensor` and `imu_sensor_broadcaster` |
| Remove the gyro bias | `/imu/data_unbiased` | `gyro_bias` in `rasptank_control` |
| Add roll and pitch | `/imu/data` | `imu_filter_madgwick` |
| Combine with the tracks | `/odometry/filtered` | `robot_localization` (EKF) |

The driver and `gyro_bias` are our own code. The rest are standard ROS packages.

## Position estimate

| Input | What is used |
|---|---|
| Tracks | Forward speed, and no sideways movement |
| Gyro | Turn rate |

The tracks' own turn rate is only a fallback for when the IMU stops.

**Use `/odometry/filtered`.** `/diff_drive_controller/odom` adds up motor commands, including heading corrections, so
its heading is wrong.

| End of the simulated test drive | Position error | Heading error |
|---|---|---|
| Tracks only | 568 mm | 87° |
| Tracks and gyro | 23 mm | under 0.5° |

- **Distance comes from motor commands.** A blocked or spinning track goes unnoticed.
- **Heading drifts slowly**, because there is no compass.
- Optical flow from the camera is planned to measure real movement.

## Where it is set

| What | File |
|---|---|
| Ranges, filter, accelerometer offsets | `src/rasptank_description/urdf/rasptank.ros2_control.xacro` |
| Mounting angles | `imu_joint` in `src/rasptank_description/urdf/rasptank.urdf.xacro` |
| Bias remover and roll/pitch filter | `src/rasptank_bringup/config/imu.yaml` |
| Position filter | `src/rasptank_bringup/config/ekf.yaml` |
| Driver | `src/rasptank_hardware/src/mpu6050.cpp`, `mpu6050_sensor.cpp` |
