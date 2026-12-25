# Design notes and status

What has been tested, what is still an estimate, and why things were built this way.

## Tested or not

| Part | On the robot | Notes |
|---|---|---|
| Pi, ROS, Wi-Fi | ✅ | |
| Servos and their directions | ✅ | One joint at a time, light load |
| IMU, mounting and offsets | ✅ | Offsets are a first estimate |
| Camera | ✅ | Lens not calibrated |
| Ultrasonic sensor | ✅ | Checked by eye at 30 cm and 3 m |
| Display | ✅ | |
| RGB LEDs | Partly | Colours and order checked. Status colours only checked in a log |
| **Track motors** | ❌ | Directions, sides and friction unknown |
| Heading hold, position filter, track calibration | ❌ | Simulation only |
| Line sensor | ❌ | No software yet |
| Battery operation | ❌ | |

## Still to measure

| Value | Now | How |
|---|---|---|
| Sprocket radius | 22 mm | Ruler |
| Track separation, centre to centre | 135 mm | Ruler |
| Shoulder to wrist | 85 mm | Ruler, joint centre to joint centre |
| Wrist to base of fingers | 75 mm | Ruler |
| Sprocket speed at full power | 10 rad/s | Time a straight run |
| Track friction, each side | Placeholder | `calibrate_tracks.py` |
| Turning slip (`wheel_separation_multiplier`) | 1.0 | Compare a commanded with a measured turn |
| Sensor to front of tracks and gripper | Unknown | Ruler. Needed for stopping at obstacles |

## Why it is built this way

| Choice | Reason |
|---|---|
| ROS 2 Jazzy | Supported to 2029 on Ubuntu 24.04. Replaces Adeept's code and the earlier `pi_robot` framework |
| Ubuntu instead of Raspberry Pi OS | ROS has ready-made packages for Ubuntu |
| Drivers as `ros2_control` plugins | Standard controllers work unchanged on the robot, on mock hardware and in simulation |
| `lgpio` instead of `pigpio` | Ubuntu 24.04 doesn't package `pigpio`'s service, and `lgpio` also works on a Pi 5 |
| Gyro bias learned only when the tracks are stopped and the readings are steady | Other filters treated slow turns, or being moved by hand, as bias |
| Heading hold with the gyro | No encoders, and the two tracks have different friction |
| Real belts in the simulation | Wheels turn without skidding, so they gave misleading results |
| Missing sensor stops the software | An earlier version published made-up IMU data when the sensor failed |

## Problems already solved

| Symptom | Cause | Solution |
|---|---|---|
| Low voltage when the servos start | Long, thin USB-C cable | Short cable, and servos start one by one |
| Ultrasonic pin "busy" | SPI was using it | `dtparam=spi=off` |
| Camera found, but no picture | Packaged library's helper crashes | Library built on the Pi |
| PC receives nothing from the robot | PC firewall | `ufw` rule |
| Simulation doesn't start on the PC | Same firewall, blocking Gazebo's own traffic | `sim.launch.py` keeps it inside the PC |
| Heading wrong from the start | IMU started before the drive controller | Fixed start-up order |
| LED program can't see the robot software | It ran as `root` | It gives up `root` after opening the LEDs |

## Planned

1. Track test: which motor is on which side, and which way it turns. Then friction calibration.
2. Battery voltage sensor, for example an INA260 at address `0x41`, with a monitor that warns and stops the tracks.
3. Line sensor.
4. Stopping at obstacles with the ultrasonic sensor.
5. Camera calibration, then optical flow to measure real movement.
