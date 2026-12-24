# Manual test scenarios

Start the simulation or the mock stack first (see [TESTING.md](TESTING.md)). In the simulation, add
`--use-sim-time` to the `ros2 topic pub` commands and leave out `use_mock_hardware`.
`check_sim.py` covers scenarios 1 to 4 automatically.

## 1. Drive straight

```bash
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/TwistStamped \
  '{header: {stamp: now}, twist: {linear: {x: 0.15}}}'
```

Stop with Ctrl+C after a few seconds.

- `/diff_drive_controller/odom` position x increases at 0.15 m/s (the limit is 0.20).
- Simulation: the robot stays within a few degrees of straight. With `heading_hold:=false` it veers
  towards its stiffer track, and odometry does not show this.
- The robot stops within about a second of the last command.

## 2. Turn on the spot

As above with `twist: {angular: {z: 0.5}}`.

- It turns left (counter-clockwise from above).
- Simulation: it turns by about the commanded amount. With `heading_hold:=false` it falls short.

## 3. Arm, gripper and camera

```bash
ros2 run rqt_joint_trajectory_controller rqt_joint_trajectory_controller
```

| Joint | Range |
|---|---|
| `shoulder_pan_joint` | -63 to 63 deg |
| `shoulder_lift_joint` | -63 to 45 deg |
| `wrist_flex_joint` | -20 to 45 deg |
| `gripper_joint` | -45 to 45 deg |
| `camera_tilt_joint` | -45 to 45 deg, starts at -20 |

- Each slider moves its joint in RViz, and in Gazebo when simulating.

## 4. IMU

Leave the robot stopped for 10 s after launch, then:

```bash
ros2 topic hz /imu/data          # 50 Hz
ros2 topic echo /imu/gyro_bias   # settled, and holds still while driving
```

- Mock: the bias settles on (0.01, -0.02, 0.03) rad/s, and `/imu/data` shows no rotation.
- Simulation: the bias settles near 0.02 rad/s, positive or negative, on each axis. While turning,
  `/imu/data` angular velocity z follows the turn rate.

## 5. Everything together

Drive with teleop while moving the arm with the sliders.

- Neither disturbs the other, and no controller goes inactive (`ros2 control list_controllers`).
