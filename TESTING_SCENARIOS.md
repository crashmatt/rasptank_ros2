# Virtual Testing Scenarios for RaspTank Pro

This document describes how to validate the robot stack using the virtual simulation environment.

## Prerequisites

```bash
sudo apt install ros-jazzy-gazebo-ros ros-jazzy-teleop-twist-keyboard
cd rasptank_ros2
colcon build --symlink-install
source install/setup.bash
```

## Scenario 1: Basic Locomotion Test

**Objective:** Verify track drive and odometry work correctly

### Setup

```bash
# Terminal 1: Gazebo
./test_virtual.sh gazebo

# Terminal 2: Robot stack
./test_virtual.sh bringup

# Terminal 3: Monitor odometry
ros2 topic echo /diff_drive_controller/odom -n 50
```

### Expected Results

1. **Gazebo Window:**
   - Robot appears on gray ground plane
   - Visible terrain with table and wall obstacles

2. **RViz Window:**
   - Robot model centered at origin
   - Axes showing x (red), y (green), z (blue)

3. **Odometry Terminal:**
   - Messages show incrementing sequence numbers
   - Position and orientation zeroed initially

### Test Procedure

```bash
# Terminal 4: Send 1m forward velocity for 2 seconds
ros2 topic pub --rate 10 /diff_drive_controller/cmd_vel geometry_msgs/TwistStamped \
  '{header: {frame_id: base_link}, twist: {linear: {x: 0.3, y: 0, z: 0}, angular: {z: 0}}}'
# Stop after 2 seconds (Ctrl+C)
```

### Validation

✅ **Pass if:**
- Robot visibly moves forward in Gazebo
- Odometry position.x increases
- TF shows base_link moved from odom frame
- Motion stops when velocity command ceases

❌ **Fail if:**
- Robot doesn't move (check /diff_drive_controller/status)
- Odometry reports x < 0.1m after 2s (too slow)
- Position goes backward

---

## Scenario 2: Rotation Test

**Objective:** Verify skid-steer rotation and angular odometry

### Setup (from Scenario 1 terminals)

```bash
# Terminal 4: Send pure rotation (0.5 rad/s = ~29°/s)
ros2 topic pub --rate 10 /diff_drive_controller/cmd_vel geometry_msgs/TwistStamped \
  '{header: {frame_id: base_link}, twist: {linear: {x: 0, y: 0, z: 0}, angular: {z: 0.5}}}'
# Stop after 4 seconds (Ctrl+C) for 180° turn
```

### Expected Results

- Robot rotates CCW in Gazebo (when viewed from above)
- Odometry θ (theta) increases
- position.x and position.y should remain ~0

### Validation

✅ **Pass if:**
- θ increases by ~2.0 rad (114°) in 4 seconds
- Track visible rotation in RViz (arrow orientation)

❌ **Fail if:**
- Robot translates (x/y change significantly)
- Rotation too slow/fast (should be ~1 rad/s actual)

---

## Scenario 3: Arm Control Test

**Objective:** Verify arm servos respond to commands

### Setup

```bash
# Terminals 1-2: Keep Gazebo and bringup running

# Terminal 3: Launch arm controller
ros2 run rqt_joint_trajectory_controller rqt_joint_trajectory_controller
```

### Expected Results

GUI shows sliders for:
- `shoulder_pan_joint` (-63° to +63°)
- `shoulder_lift_joint` (-63° to +45°)
- `wrist_flex_joint` (-20° to +45°)
- `gripper_joint` (-45° to +45°)
- `camera_tilt_joint` (-45° to +45°, default -20°)

### Test Procedure

1. **Shoulder Pan:** Slide left-right
   - Arm base should rotate
   - Visible in Gazebo and RViz

2. **Shoulder Lift:** Slide up-down
   - Upper arm should rotate
   - Should reach floor (-63°) and overhead (+45°)

3. **Wrist Flex:** Slide to rotate wrist
   - Gripper orientation changes

4. **Gripper:** Slide to open/close
   - Fingers should separate/close

5. **Camera Tilt:** Adjust camera angle

### Validation

✅ **Pass if:**
- All sliders move arm visibly in both Gazebo and RViz
- No errors in terminal

❌ **Fail if:**
- Arm doesn't move
- Errors like "joint not found"

---

## Scenario 4: IMU Sensor Test

**Objective:** Verify the IMU chain and gyro bias removal in mock mode

Start bringup with mock hardware, leave the robot stopped for 10 s, then check:

```bash
ros2 topic hz /imu/data          # 50 Hz
ros2 topic echo /imu/data_raw    # gyro (0.01, -0.02, 0.03) rad/s, accel z 9.81 m/s^2
ros2 topic echo /imu/gyro_bias   # settles on the raw gyro values
```

Drive with teleop and watch `/imu/gyro_bias`.

✅ **Pass if:** the bias settles, holds while driving, and `/imu/data` angular velocity stays near 0
(the mock IMU does not follow the drive commands).

---

## Scenario 5: Full Integration with Teleop

**Objective:** End-to-end test with keyboard control

### Setup

```bash
# Use quick launch:
./test_virtual.sh all
```

This opens 3 windows:
1. Gazebo (simulation physics)
2. Bringup (controllers, IMU and RViz)
3. Teleop (keyboard control)

### Test Sequence

**Phase 1: Drive Forward**
- Press `i` (forward) for 2 seconds
- Watch robot move in Gazebo
- Check RViz odom frame follows

**Phase 2: Rotate**
- Press `j` (left) for 3 seconds
- Robot should turn CCW
- Odometry θ should increase

**Phase 3: Backward**
- Press `,` (backward) 
- Robot reverses

**Phase 4: Teleop Speed Adjustment**
- Press `u` to increase speed
- Press `o` to decrease speed
- Try driving again with different speeds

**Phase 5: Control Arm During Motion**
- Keep `i` pressed in one terminal
- Run `rqt_joint_trajectory_controller` in another
- Move arm while robot drives
- Arm should move independently of base

### Expected Behavior

- **Gazebo:** Smooth physics, robot doesn't clip through ground
- **RViz:** Smooth motion of arm, base, and camera
- **IMU:** Constant 100 Hz publications
- **Terminal:** No errors or warnings

### Validation Checklist

✅ Drive commands work  
✅ Rotation smooth and responsive  
✅ Arm moves while driving  
✅ No collision detection errors  
✅ No NaN in transforms  
✅ All 100 Hz IMU data received  

---

## Performance Benchmarks

| Metric | Target | Acceptable |
|--------|--------|-----------|
| Gazebo FPS | 60 | 30+ |
| IMU latency | <10ms | <50ms |
| Odometry rate | 50 Hz | 30+ Hz |
| Arm response | <100ms | <500ms |
| TF updates | 50 Hz | 10+ Hz |

Monitor with:
```bash
# Check FPS (in Gazebo top-left)
# Check rates:
ros2 topic hz /imu/data
ros2 topic hz /diff_drive_controller/odom
ros2 topic hz /joint_states
```

---

## Common Issues and Fixes

### Issue: "Gazebo crashed"
**Solution:**
```bash
# Restart with verbose output
GZ_SIM_RESOURCE_PATH=/opt/ros/jazzy/share \
ros2 launch rasptank_description gazebo.launch.py
```

### Issue: "Controller failed to activate"
**Solution:**
Check the hardware status:
```bash
ros2 service call /controller_manager/list_controllers std_srvs/Empty
```
If empty, check bringup logs for errors.

### Issue: "Robot clips through ground"
**Solution:**
Check Gazebo physics settings in `worlds/empty_table.world`. 
Increase `max_step_size` and check collision geometry.

---

## Success Criteria

A virtual test is successful when ALL of the following are true:

1. ✅ Robot moves smoothly in both directions
2. ✅ Rotation works without translational drift
3. ✅ Arm reaches all joint limits
4. ✅ IMU data is continuous and reasonable
5. ✅ No error messages in any terminal
6. ✅ No NaN/Inf in RViz
7. ✅ Odometry TF tree complete
8. ✅ All topics publishing at expected rates

If any check fails, review the specific scenario that covers that feature.

---

## Next: Real Hardware Testing

Once all virtual tests pass, the robot is ready for:
1. Physical assembly on Raspberry Pi
2. Hardware driver initialization
3. Sensor calibration on real data
4. Field testing and tuning

See main [README.md](README.md) for real hardware bring-up instructions.
