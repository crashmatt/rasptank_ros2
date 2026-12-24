# ROS2 RaspTank Virtual Testing Guide

This guide covers setting up and running the RaspTank Pro robot in simulation using Gazebo and ROS2.

## Quick Start

### 1. Launch Gazebo simulation
```bash
cd rasptank_ros2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rasptank_description gazebo.launch.py
```

This starts:
- Gazebo server (physics simulation)
- Gazebo client (visualization)
- Robot state publisher (TF transforms)
- Entity spawner (adds robot model)

### 2. Launch the robot stack with mock hardware (in another terminal)
```bash
source install/setup.bash
ros2 launch rasptank_bringup bringup.launch.py use_mock_hardware:=true rviz:=true
```

This starts:
- Track drive controller (skid-steer)
- Arm, gripper, and camera tilt controllers
- Differential drive controller
- RViz for visualization

### 3. Launch the IMU sensor in mock mode (in another terminal)
```bash
source install/setup.bash
ros2 launch rasptank_imu imu.launch.py use_mock_hardware:=true
```

### 4. Test teleop (in another terminal)
```bash
source install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
```

Control the robot with **i/j/k/l** keys (forward/left/backward/right).

## Testing Scenarios

### A. Drive and check odometry

**Terminal 1:** Gazebo
```bash
ros2 launch rasptank_description gazebo.launch.py
```

**Terminal 2:** Bringup
```bash
ros2 launch rasptank_bringup bringup.launch.py use_mock_hardware:=true rviz:=true
```

**Terminal 3:** Monitor odometry
```bash
ros2 topic echo /diff_drive_controller/odom | head -20
```

**Terminal 4:** Send velocity commands
```bash
ros2 topic pub --once /diff_drive_controller/cmd_vel geometry_msgs/TwistStamped \
  '{header: {frame_id: base_link}, twist: {linear: {x: 0.5, y: 0, z: 0}, angular: {z: 0}}}'
```

Watch the robot move in Gazebo and check that odometry updates.

### B. Control the arm

**Terminal 3:** Launch arm controller GUI
```bash
ros2 run rqt_joint_trajectory_controller rqt_joint_trajectory_controller
```

Slide the joint controllers to move the arm. Visual should update in both Gazebo and RViz.

### C. Test IMU sensor

**Terminal 3:** Launch IMU
```bash
ros2 launch rasptank_imu imu.launch.py use_mock_hardware:=true
```

**Terminal 4:** Monitor IMU data
```bash
ros2 topic echo /imu/data --rate 10
```

You should see rotating gravity vectors (mock data simulating a rotating robot).

### D. Full system test with teleop

Run all four terminals from Quick Start above. Control with keyboard:
- **i** = forward
- **,** = backward  
- **j** = turn left
- **l** = turn right
- **u/o** = increase/decrease max speed
- **m/,** = increase/decrease turn rate

Watch:
1. Robot moves in Gazebo window
2. TF transforms update in RViz
3. Odometry topic publishes motion
4. Joint states update for arm control

## Diagnostic Commands

### Check if Gazebo is running
```bash
ros2 topic list | grep gazebo
```

### Monitor simulation clock
```bash
ros2 topic echo /clock
```

Should show timestamps advancing if simulation is running.

### View all robot joints
```bash
ros2 node list | grep controller
```

Should list:
- `diff_drive_controller`
- `arm_controller`
- `gripper_controller`
- `camera_tilt_controller`
- `joint_state_broadcaster`

### Check robot state
```bash
ros2 topic echo /joint_states
```

Shows all joint positions and velocities.

### View TF tree
```bash
ros2 run tf2_tools view_frames
# Then: evince frames.pdf
```

Shows complete frame hierarchy.

## Troubleshooting

### "gazebo: command not found"
Install Gazebo:
```bash
sudo apt install gazebo gz-sim
```

For ROS2 Jazzy:
```bash
sudo apt install ros-jazzy-gazebo-ros
```

### Physics seems wrong (robot sliding, not responding)
Check in Gazebo that the robot is on the ground plane (z ~0.022m above ground).
If robot is floating, the physics may be misconfigured.

### Controllers not starting
Check:
```bash
ros2 topic list | grep controller
```

If empty, check bringup logs:
```bash
ros2 launch rasptank_bringup bringup.launch.py use_mock_hardware:=true 2>&1 | grep -i error
```

### RViz not showing robot
In RViz menu:
1. File → Reset View
2. Add display (bottom left) → TF (to see frames)
3. Set Fixed Frame to `odom` or `base_footprint`

### IMU data looks wrong in mock mode
Mock mode generates a rotating gravity vector. This is intentional for testing.
Accelerometer should:
- Always have magnitude ~9.81 m/s² (gravity)
- Rotate as the simulated body rotates
- Gyro should show angular velocity around Z axis

## Performance Expectations

| Metric | Value |
|--------|-------|
| Gazebo FPS | 60+ (depends on graphics) |
| Simulation speed | 1x real-time (can be faster/slower) |
| IMU publish rate | 100 Hz (mock) |
| Odometry rate | 50 Hz (via diff_drive_controller) |
| Arm update rate | 10 Hz (servo rate limit) |

## Next Steps

Once virtual testing is working:

1. **Test on real hardware:**
   - Flash Pi with Ubuntu 24.04
   - Build ROS2 workspace on Pi
   - Launch with `use_mock_hardware:=false`

2. **Sensor integration:**
   - Replace mock IMU with real pigpio driver
   - Add ultrasonic rangefinder sensor node
   - Add IR line sensor for line-following

3. **Advanced features:**
   - Add imu_filter_madgwick for AHRS
   - Implement robot_localization EKF
   - Add navigation stack (Nav2)

## References

- [Gazebo ROS2 Integration](https://docs.ros.org/en/jazzy/Tutorials/Advanced/Simulators/Gazebo/Gazebo.html)
- [ros2_control with Gazebo](https://control.ros.org/master/doc/ros2_control/hardware_interface/doc/different_examples.html)
- [teleop_twist_keyboard](https://github.com/ros2/teleop_twist_keyboard)
- [RViz User Guide](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/RViz/RViz-User-Guide.html)
