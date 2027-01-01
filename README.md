# rasptank_ros2

ROS 2 (Jazzy) software for the **Adeept RaspTank Pro** (tracked base, 3-DOF arm with gripper,
camera tilt, MPU6050, ultrasonic, IR line sensor, WS2812 LEDs, OLED).

- **To use the robot:** [user guide](USER_GUIDE.md)
- **Wiring, servos, IMU, drivers and other background:** guides in [docs](docs). Start with [hardware](docs/hardware.md), or
  open `docs/index.html` in a browser. After changing a guide, run `docs/build.py`.

This file covers installation, calibration and the main functions.

This replaces both the vendor code and the earlier custom ZMQ framework:

| Folder | What it is |
|---|---|
| `../Adeept_RaspTankPro` | Vendor code (fork of `adeept/Adeept_RaspTankPro`). Reference for pins and hardware. |
| `../pi_robot` | Previous custom framework (ZMQ, Qt). Reference for calibration, AHRS, optical flow, vision. |
| `rasptank_ros2` (this) | ROS 2 workspace. |

Open `rasptank_ros2.code-workspace` in VS Code to get all three side by side.

## Packages

| Package | Contents |
|---|---|
| `rasptank_description` | URDF/xacro model, `ros2_control` hardware description, RViz configs, `display.launch.py` |
| `rasptank_hardware` | C++ `ros2_control` plugins: `TrackDriveSystem` (L298 via lgpio), `Pca9685ServoSystem` (PCA9685 via i2c-dev) and `Mpu6050Sensor` (MPU6050 via i2c-dev). All have a mock mode. |
| `rasptank_control` | `heading_hold`: corrects veering and under-turning with the IMU |
| `rasptank_sim` | Gazebo simulation: `sim.launch.py`, a test arena and an automatic check. PC only. |
| `rasptank_bringup` | `bringup.launch.py`, `config/controllers.yaml` and `config/imu.yaml` |

Controllers:

| Controller | Joints | Interface |
|---|---|---|
| `diff_drive_controller` | `left_track_joint`, `right_track_joint` | `/cmd_vel` (`geometry_msgs/TwistStamped`) → `/diff_drive_controller/odom` (tracks only) |
| `arm_controller` | `shoulder_pan_joint`, `shoulder_lift_joint`, `wrist_flex_joint` | `FollowJointTrajectory` action |
| `gripper_controller` | `gripper_joint` | `FollowJointTrajectory` action |
| `camera_tilt_controller` | `camera_tilt_joint` | `FollowJointTrajectory` action |
| `joint_state_broadcaster` | all | `/joint_states` |
| `imu_sensor_broadcaster` | `imu` sensor | `/imu/data_raw` (`sensor_msgs/Imu`) |

## IMU

`bringup.launch.py` starts the whole chain. The driver and the bias removal are ours; the rest are standard packages.

| Topic | From | Contents |
|---|---|---|
| `/imu/data_raw` | `Mpu6050Sensor` + `imu_sensor_broadcaster` | Accelerometer and gyro as measured |
| `/imu/data_unbiased` | `gyro_bias` in `rasptank_control` | Gyro bias removed |
| `/imu/gyro_bias` | `gyro_bias` in `rasptank_control` | Current bias estimate |
| `/imu/data` | `imu_filter_madgwick` | Roll and pitch added. Yaw drifts (no magnetometer) |

Gyro bias is learned only while the tracks are stopped and the readings are steady, and held otherwise:

- **Leave the robot still for about 20 s after launch.** The IMU can take 10 s to start on the Pi. Then it needs
  one steady second, and publishes nothing on `/imu/data` until it has had it.
- Moving the robot by hand doesn't upset the bias, and the turn is seen.
- At rest the published angular velocity is exactly 0.

If the MPU6050 doesn't respond at startup, the whole control node stops with an error, tracks and arm
included. Use `use_imu:=false` to run without it.

## Camera

`bringup.launch.py` starts the Pi camera on real hardware (`use_camera:=false` turns it off). Size, frame
rate and JPEG quality are in `config/camera.yaml`.

- **Over Wi-Fi, use `/camera/image_raw/compressed`.** `/camera/image_raw` is only practical on the Pi.
- The Pi needs its own build of libcamera (step 4 below). Without it the camera is found but sends no images.
- White balance is set for indoor light. See `AwbMode` in the same file for daylight.
- If no images reach the PC, check its firewall: `ufw` blocks ROS traffic from the robot unless allowed,
  e.g. `sudo ufw allow from <robot address> proto udp`.
- The lens is calibrated for 640 x 480. `/camera/camera_info` holds the result.

## Ultrasonic rangefinder

`/ultrasonic/range` (`sensor_msgs/Range`, 10 Hz, 0.02 to 4 m) from `ultrasonic_node`, started by
`bringup.launch.py` (`use_ultrasonic:=false` turns it off). To see it in RViz, add a Range display.

- `inf` means nothing in range. If the sensor doesn't answer at all, nothing is published and a
  warning is logged, so code that relies on it must check the age of the last message.
- Soft, thin or angled objects may not echo. Don't rely on it alone to avoid obstacles.
- The `obstacle_stop` node uses it to stop the robot, see [Obstacle stop](#obstacle-stop).
- Mock hardware always reports 1 m. It is not simulated in Gazebo.
- `tools/install_services.sh` makes it start at power-up on the Pi. `bringup.launch.py` then uses that
  one instead of starting its own, also with mock hardware.

## Status display

`status_display.py` shows the robot's address, Wi-Fi signal, whether the robot software is running, the
ultrasonic distance and warnings (low supply voltage, hot processor) on the 128x64 display. It runs as a
service from power-up, separate from `bringup.launch.py`: install it on the Pi with
`tools/install_services.sh`. After changing `ROS_DOMAIN_ID`, run that again.

It shares the I2C bus with the IMU and servos, so it comes last: it sends only what changed, in small
pieces with pauses between them.

## Status LEDs

`status_leds.py` shows the robot's state on the six LEDs. It is installed as a service together with the
display.

| LEDs | Meaning |
|---|---|
| Dim blue | Robot software not running |
| Dim green | Robot software running |
| Blinking amber on one side | Turning to that side |
| Blinking red | Low supply voltage, hot processor, or tracks stopped because the robot didn't turn |

Programs on the robot can set a side's colour by publishing `std_msgs/ColorRGBA` on `/leds/left` or
`/leds/right` at least twice a second. Colours sent from other computers are ignored.

## PC setup (Ubuntu 24.04)

Install ROS 2 Jazzy natively (desktop, for RViz and rqt):

```bash
sudo apt install software-properties-common curl
sudo add-apt-repository universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
  http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list
sudo apt update
sudo apt install ros-jazzy-desktop python3-colcon-common-extensions python3-rosdep liblgpio-dev
sudo rosdep init && rosdep update
```

(Check the [official install guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
if any step has changed.)

Build:

```bash
cd rasptank_ros2
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

## Run without hardware (mock)

```bash
ros2 launch rasptank_bringup bringup.launch.py use_mock_hardware:=true
```

In other terminals (each `source install/setup.bash`):

```bash
# drive (i/j/k/l keys)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
# arm, gripper and camera tilt sliders
ros2 run rqt_joint_trajectory_controller rqt_joint_trajectory_controller
```

Just the model with joint sliders: `ros2 launch rasptank_description display.launch.py`.

## Obstacle stop

`/cmd_vel` first goes through the `obstacle_stop` node, which slows the robot down and stops it before what the
ultrasonic sensor sees. Reversing and turning are not limited.

- Settings: `rasptank_bringup/config/obstacle_stop.yaml`. Turn it off with `obstacle_stop:=false`.
- It uses the nearest of the last three readings. Without readings for 0.5 s, it doesn't drive forwards.
- `/drive/obstacle` is true while it holds the robot back.
- It brakes for the robot's real speed, which it measures from how quickly the distance shrinks. On 2026-12-28, on
  laminate with a full battery, the robot drove about 1.3 times as fast as told. Told to drive at 0.25 m/s towards a box,
  it stopped 26 cm from it (21 cm before the speed was measured). Other speeds and floors have not been tried.
- It is off with `raw_track_duty:=true`, for the track measurements.

### Facing an object, driving up to it and picking it up

All three need `find_objects:=true`, and they move the robot. On 2026-12-31 the real robot found a blue cardboard box
(20 mm wide, 100 mm high) 65 cm ahead with `find_method:=narrow`, drove up to it on laminate and lifted it. Low objects
and retries after a miss have only been tested in the simulation.

```bash
ros2 run rasptank_bringup face_object.py        # swings the arm's base towards the nearest object, tracks stay still
ros2 run rasptank_bringup approach_object.py    # raises the arm and drives up to about 9 cm from it
ros2 run rasptank_bringup pick_up.py            # the same, then grips it and lifts it
```

- The arm's base reaches 55 degrees to each side.
- The approach first raises the arm, turns its base to the centre and points the camera at the floor ahead, slowly and
  from wherever they were. When the software stops, the servos keep holding, also an object in the gripper. Don't leave the gripper closed on something for long: its servo keeps pushing.
- Hard, flat objects work best. The ultrasonic sensor doesn't hear a sponge, and nothing hard to see should stand in the
  way: the obstacle stop goes by the same sensor. The robot's own shadow makes things harder to see from close by.
- If the ultrasonic sensor sees the object too, the robot drives up to it in one go, to about 20 cm. Otherwise it goes in
  stages and looks again after each.
- A program that keeps sending the distance it wants on `/drive/approach` may drive closer than 25 cm: in one go until
  18 cm are left at the least, and from there on only in short pushes with a rest after each. Half a second after the
  last message, 25 cm applies again.
- `approach_object.py` stops if the ultrasonic sensor never sees the object. That includes things lower than about 5 cm,
  unless you add
  `--ros-args -p low:=true`.  Once the sensor has seen it, a narrow object may slip out of the beam sideways: then the camera takes over.
- `pick_up.py` is for things up to 3 cm wide and 4 to 12 cm high. It refuses wider ones. It closes 18 mm further than the
  width that the camera sees, because the gripper has slack: change it with `--ros-args -p squeeze:=0.018`. On the robot, a box slipped out
  with 8 mm and slid a little with 14 mm; 18 mm has not been tried there yet. In the simulation it lifted sticks of
  22 x 22 mm, 50 and 120 mm high, with 14 mm: that gripper has no slack, and 18 mm often pushed the stick out.
- Things that the ultrasonic sensor looks over are gripped 2 cm above the floor, with the gripper pointing down, 4 to
  7 cm in front of the tracks. The camera sees the floor only from about 16 cm on. The last pushes go by how much
  nearer the sensor sees whatever is behind the object, or by reckoning if it sees nothing there.
  If it doesn't point at the object before these pushes, or loses an object that the sensor saw, it reverses 10 to 15 cm and lines up again, twice at most.
- **Afterwards `pick_up.py` reverses about 20 cm** and checks with the camera that nothing of the object's colour is left
  on the floor there. If the object still stands, it tries once more. If it lies there, it says that it fell over and
  gives up. If the floor has nearly the same colour, it says that it can't tell. Only tested in the simulation so far.
- Things that the sensor sees are gripped at 5 cm or higher, so that the back of the gripper stays clear of them. If the
  sensor misses a tall thing, the gripper comes down on top of it.
- For a pick-up the upper arm goes below level. The camera then fits between its two side plates, so they don't collide.
  The model has the arm as one solid bar, which looks as if they did.
- Checks: start the simulation with `objects:=true`, then `ros2 run rasptank_sim check_face.py`, `check_approach.py`
  (also with `--turned` or `--low`) or `check_pick_up.py` (also with
  `--turned`, `--low`, `--moved` or `--wide`).

## Heading hold

The commands then go through the `heading_hold` node, which compares the commanded turn rate with the gyro
and corrects the difference. So the robot drives straight and turns by the commanded amount despite
uneven or slipping tracks. Tune the tracks first (`calibrate_tracks.py`); this handles what is left.

- Settings: `rasptank_bringup/config/heading_hold.yaml`. Turn it off with `heading_hold:=false`.
- It holds the heading while driving, not while stopped, and starts afresh after each stop.
- Without fresh IMU data commands pass through uncorrected, with a warning.
- It is off with mock hardware, whose IMU does not follow the motion.

## Odometry

Use `/odometry/filtered`, or the TF `odom → base_footprint`. They come from a `robot_localization` EKF
(`rasptank_bringup/config/ekf.yaml`) that takes speed from the tracks and turn rate from the gyro.

- `/diff_drive_controller/odom` only adds up the motor commands, heading corrections included, so its
  heading is wrong. It is an input to the EKF, not something to navigate by.
- Distance still comes from commanded speed: a slipping or blocked track goes unnoticed. Optical flow
  (roadmap step 5) should fix that. Heading drifts slowly, as there is no compass.
- With mock hardware or `use_imu:=false` there is no EKF, and the drive controller publishes the TF.

## Simulate in Gazebo

```bash
ros2 launch rasptank_sim sim.launch.py
# in another terminal
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p use_sim_time:=true
```

Same controllers, config and IMU chain as the robot, with skidding tracks and separate stiction on
each side. See [TESTING.md](TESTING.md).

## Docker (clean build and tests, no ROS install needed)

```bash
docker/run.sh colcon build --symlink-install
docker/run.sh bash -c "colcon test && colcon test-result --verbose"
SIM=1 docker/run.sh bash  # same, with Gazebo (headless)
docker/run.sh bash      # shell with the workspace sourced
```

The image is headless (no RViz). It runs as your user, so build output stays yours.

## On the robot (Pi 4)

1. Flash **Ubuntu Server 24.04 64-bit** (Raspberry Pi Imager). A spare SD card keeps the old setup intact.
2. In `/boot/firmware/config.txt` enable I2C (`dtparam=i2c_arm=on`) and disable SPI (`dtparam=spi=off`;
   it takes the ultrasonic sensor's echo pin), then
   `sudo apt install i2c-tools && sudo usermod -aG dialout,i2c,video $USER`, and log out and back in.
   `dialout` owns `/dev/gpiochip0`; installing `i2c-tools` creates the `i2c` group and gives it
   `/dev/i2c-1`. Check with `ls -l` if access is refused.
3. Add the ROS apt source as in "PC setup", but install `ros-jazzy-ros-base` (no desktop needed) with
   `build-essential python3-colcon-common-extensions python3-rosdep liblgpio-dev git`, and run
   `sudo rosdep init && rosdep update`. Then get and build the code, without the simulation and the
   PC-only GUI tools:

   ```bash
   git clone https://github.com/crashmatt/rasptank_ros2.git && cd rasptank_ros2
   source /opt/ros/jazzy/setup.bash
   rosdep install --from-paths src/rasptank_{hardware,control,description,bringup} --ignore-src -y \
     --skip-keys "rviz2 joint_state_publisher_gui rqt_joint_trajectory_controller"
   colcon build --symlink-install --packages-skip rasptank_sim
   source install/setup.bash
   ```
4. Build libcamera for the camera, about 10 minutes: `tools/build_libcamera_pi.sh`.
5. Optional, start the status display, LEDs and ultrasonic sensor at power-up: `tools/install_services.sh`.
6. Run: `ros2 launch rasptank_bringup bringup.launch.py rviz:=false`.
   RViz and teleop run on the PC. Both machines need the same `ROS_DOMAIN_ID` and the same network.
   If discovery over Wi-Fi is unreliable, use a discovery server or `rmw_zenoh`.

⚠️ **First run on real hardware: put the robot on a stand, tracks off the ground.**
On start-up the servos switch on one by one, half a second apart: camera, gripper, wrist, base rotation, shoulder. They
start where they were last. There's no feedback, so if the arm was moved by hand in between, it jumps back. Without a
saved position, such as on the very first start, they jump to mid-travel.

## Calibration TODO

All of these are estimates or carried over, and need checking on the robot:

- [x] Dimensions in `rasptank.urdf.xacro`: measured. Keep `wheel_separation` in `controllers.yaml` in step.
  `wheel_radius` (0.022) is only a unit there, because the speeds were measured with it.
- [x] Track friction and speed, per side: measured on laminate. Repeat for another floor (below).
- [ ] `wheel_separation_multiplier` in `controllers.yaml`: a guess until turning is measured.
- [x] Track sides and directions: tested on the robot, see [Tracks](docs/tracks.md).
- [x] Arm directions, angles and lengths: measured, see [Servos](docs/servos.md).
- [ ] Camera tilt: only its direction has been checked.
- [x] IMU mounting: measured by tilting the robot. The chip faces backwards (x back, y right, z up), and
  `rpy` on `imu_joint` accounts for it. Repeat if the board is moved.
- [ ] Accelerometer `accel_offset_*` and `accel_scale_*` in `rasptank.ros2_control.xacro`: the offsets are a
  first estimate from three poses, and the scales are not measured. To do it fully, rest the robot
  with each axis up, then down. `offset = (up + down) / 2`, `scale = 9.80665 / ((up - down) / 2)`.

### Track friction

The two tracks have different stiction. `calibrate_tracks.py` drives one track at a time and uses the
gyro to see when the robot starts and stops turning. Put the robot on its normal floor, not on the
stand, with half a metre clear all round and a charged battery. Then, on the Pi:

```bash
ros2 launch rasptank_bringup bringup.launch.py raw_track_duty:=true rviz:=false
# in another terminal
ros2 run rasptank_bringup calibrate_tracks.py
```

It turns the robot slowly back and forth for a minute or two and prints `start_duty` for
`rasptank.ros2_control.xacro`, plus matching values for the simulation. Ctrl+C stops it. It also
reports motors that are swapped or reversed. On a grippy floor, add `--ros-args -p max_duty:=0.9`.

Then point the robot straight at a flat wall 1.8 to 2.5 m away, with free space on all sides, and
measure driving straight. This drives at the wall and back five times, using the ultrasonic sensor for
the speed, and prints `min_duty` and `max_wheel_velocity`:

```bash
ros2 run rasptank_bringup measure_straight.py
```

Restart bringup without `raw_track_duty` afterwards.

## Roadmap

1. ✅ Model, hardware plugins with mock mode, controllers, teleop
2. ✅ IMU: MPU6050 → bias removal → `imu_filter_madgwick` (sensor driver checked on the robot, filters in mock and simulation only)
3. ✅ Ultrasonic → `sensor_msgs/Range`. Next, the IR line sensor
4. ✅ Camera (`camera_ros`), with its lens calibrated. Next, vision nodes ported from `pi_robot/image_process`
5. Odometry: ✅ `robot_localization` EKF with tracks + gyro. Next, add optical flow (from `pi_robot/tools/optical_flow.py`)
6. ✅ Display, LEDs. Next, behaviours (line following, tracking, obstacle avoidance), browser UI (Foxglove)

## Notes

- `build/`, `install/` and `log/` have the Dropbox-ignore attribute set, so build output isn't synced.
  If you delete them, re-mark them after the next build:
  `for d in build install log; do setfattr -n user.com.dropbox.ignored -v 1 $d; done`
- ROS version: Jazzy on 24.04, supported to May 2029. The plugins already use the
  `on_init(HardwareComponentInterfaceParams)` API that Kilted and Lyrical use, so a later move to
  Lyrical (26.04) should be small.
