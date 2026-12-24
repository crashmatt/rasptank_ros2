# Arm and camera servos

Channels, directions, limits and calibration of the five servos, and how they start.

![Arm at the middle position](images/arm.svg)

## The five servos

| Joint | Channel | Limits | Positive moves it | At 0° | `direction` |
|---|---|---|---|---|---|
| `shoulder_pan_joint` | 0 | -63° to 63° | Left | Straight ahead (assumed) | 1 |
| `shoulder_lift_joint` | 1 | -63° to 45° | Up | Upper arm 45° up, leaning forwards | 1 |
| `wrist_flex_joint` | 2 | -20° to 45° | Up | At a right angle to the upper arm, so 45° down | -1 |
| `gripper_joint` | 3 | -45° to 45° | Open | Half open (not measured) | 1 |
| `camera_tilt_joint` | 4 | -45° to 45° | Up | Level (assumed) | 1 |

The directions were checked on the robot by moving each joint 10° and back. The angles at 0° were judged by eye.

Two settings affect direction, so take care which one you change:

- **`direction` in `rasptank.ros2_control.xacro`** changes which way the servo turns.
- **The joint's `axis` in `rasptank.urdf.xacro`** only changes what the model in RViz thinks is positive.

If the robot and RViz disagree but the servo's own direction suits you, change the axis. The limits are not
symmetrical, so if you reverse `direction`, swap and negate the limits in both files.

## From angle to pulse

The PCA9685 sends each servo a pulse 50 times a second. Its width sets the angle:

```
pulse = 1500 µs + angle × direction × 11.1 µs per degree + center_offset_us
```

- That is 800 to 2200 µs over 126°, carried over from `pi_robot`.
- The pulse never goes outside 800 to 2200 µs, and the angle never outside the joint's limits.
- One step of the driver chip is about 4.9 µs, or 0.44°. That is the finest movement possible.

To trim a joint that is slightly off at 0°, set its `center_offset_us`: 11 µs is about 1°.

## Starting and stopping

- **At start-up every servo goes to 0°**, one after the other, half a second apart: camera, gripper, wrist, base
  rotation, shoulder. This keeps their starting currents from adding up. The time is `start_interval`.
- **When the software stops, the servos keep holding**, so the arm doesn't drop. Release them with
  `tools/release_servos.sh`, or set `release_on_shutdown` to `true`.
- **On a restart, servos that are holding keep holding** until their turn. The driver doesn't restart the chip if
  it is already running at the right frequency.
- After a power cut, all outputs are off and the arm is limp.

## Limitations

- **Servos don't report their position.** ROS shows the commanded position, even if the arm is blocked.
- **Nothing prevents collisions.** In the model, the lowest shoulder position puts the gripper about 5 cm below
  the floor.
- The arm lengths are estimates: 85 mm shoulder to wrist, 75 mm wrist to the base of the fingers.

## Where it is set

| What | File |
|---|---|
| Channels, limits, pulse widths, trims, start order | `src/rasptank_description/urdf/rasptank.ros2_control.xacro` |
| Lengths, neutral angles, axes | `src/rasptank_description/urdf/rasptank.urdf.xacro` |
| Driver | `src/rasptank_hardware/src/pca9685_servo_system.cpp`, `pca9685.cpp` |
| Controllers | `src/rasptank_bringup/config/controllers.yaml` |
