# Software overview

The packages, programs, topics and settings that make up the robot software, and how they connect.

ROS 2 Jazzy on Ubuntu 24.04, on both the robot and the PC.

![Data flow](images/software.svg)

## Packages

| Package | Contents |
|---|---|
| `rasptank_description` | Robot model (URDF), hardware settings, RViz layout |
| `rasptank_hardware` | Drivers for the tracks, servos, IMU and ultrasonic sensor |
| `rasptank_control` | `heading_hold` |
| `rasptank_bringup` | Start-up file, settings, display and LED programs, track calibration |
| `rasptank_sim` | Gazebo simulation. PC only |

## Drivers

The first three are plugins for `ros2_control`, the standard ROS system for robot hardware. One program,
`ros2_control_node`, runs them all, 50 times a second. The controllers on top of them are standard packages.

| Driver | Hardware | Reaches it through |
|---|---|---|
| `TrackDriveSystem` | L298P, 2 motors | `lgpio` (`/dev/gpiochip0`) |
| `Pca9685ServoSystem` | PCA9685, 5 servos | `/dev/i2c-1` |
| `Mpu6050Sensor` | MPU6050 | `/dev/i2c-1` |
| `ultrasonic_node` | Ultrasonic sensor | `lgpio` |
| `status_display.py` | SSD1306 display | `/dev/i2c-1` |
| `status_leds.py` | WS2812 LEDs | `rpi_ws281x` |
| `camera_ros` (standard) | OV5647 camera | `libcamera` |

`mock_hardware` makes the first four run without touching any hardware.

## Topics

| Topic | Contents |
|---|---|
| `/cmd_vel` | Drive commands (`TwistStamped`). Publish here |
| `/cmd_vel_checked` | Commands after the obstacle stop |
| `/diff_drive_controller/cmd_vel` | Commands after heading correction |
| `/diff_drive_controller/odom` | Movement according to the motor commands |
| `/odometry/filtered` | Best position estimate |
| `/imu/data_raw`, `/imu/data_unbiased`, `/imu/data` | IMU: raw, bias removed, with roll and pitch |
| `/joint_states` | Track and servo positions, as commanded |
| `/camera/image_raw/compressed` | Video |
| `/drive/obstacle` | True while an obstacle, or a missing distance reading, stops the robot |
| `/drive/stuck` | True after the tracks were stopped because the robot didn't turn |
| `/ultrasonic/range` | Distance |
| `/leds/left`, `/leds/right` | LED colours from other programs |

The arm, gripper and camera tilt are moved with `FollowJointTrajectory` actions, for example
`/arm_controller/follow_joint_trajectory`.

## Start-up options

For `ros2 launch rasptank_bringup bringup.launch.py`:

| Option | Default | Effect |
|---|---|---|
| `use_mock_hardware` | `false` | `true`: no real hardware |
| `rviz` | `true` | Use `false` on the robot |
| `use_imu` | `true` | `false`: also turns off heading hold and the position filter |
| `heading_hold` | `true` | Corrects veering with the gyro |
| `obstacle_stop` | `true` | Stops before obstacles seen by the distance sensor |
| `use_camera` | On with real hardware | |
| `use_ultrasonic` | On, unless its service runs or in the simulation | |
| `raw_track_duty` | `false` | `true`: only for `calibrate_tracks.py` |
| `gpio_chip` | `0` | Correct for the Pi 4 |

Order of start-up: the main controllers, then the drive controller, then the IMU. The IMU has to come after the
drive controller. See [IMU and position](imu-odometry.md).

## Settings files

| File | Settings |
|---|---|
| `rasptank_description/urdf/rasptank.ros2_control.xacro` | Pins, addresses, servo and motor calibration, IMU ranges |
| `rasptank_description/urdf/rasptank.urdf.xacro` | Dimensions, joint axes, sensor positions |
| `rasptank_bringup/config/controllers.yaml` | Speed limits, controllers |
| `rasptank_bringup/config/heading_hold.yaml` | Heading correction |
| `rasptank_bringup/config/obstacle_stop.yaml` | Obstacle stop |
| `rasptank_bringup/config/imu.yaml` | Gyro bias, roll and pitch filter |
| `rasptank_bringup/config/ekf.yaml` | Position filter |
| `rasptank_bringup/config/camera.yaml` | Camera |
| `rasptank_sim/config/track_motors.yaml` | Simulated track friction |

All are under `src/`.

## Simulation

The simulation runs the same controllers, IMU chain and settings, with Gazebo in place of the hardware drivers. The
tracks are real belts that skid when turning, not wheels. A small program, `track_motors`, applies the real driver's
power calculation and a guessed friction for each side.

It doesn't simulate the ultrasonic sensor, camera, display or LEDs. See [Testing](../TESTING.md).
