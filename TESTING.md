# Testing without the robot

| | Mock hardware | Gazebo |
|---|---|---|
| Start | `ros2 launch rasptank_bringup bringup.launch.py use_mock_hardware:=true` | `ros2 launch rasptank_sim sim.launch.py` |
| Runs our hardware plugins | Yes, without I/O | No, Gazebo replaces them |
| Physics, collisions | No | Yes |
| IMU | Fixed values, ignores driving | Follows the simulated motion, with noise and bias |

Run one or the other, not both. In each, Gazebo or the mock is started together with the
controllers, the IMU chain and RViz.

## Simulation

```bash
ros2 launch rasptank_sim sim.launch.py              # Gazebo window and RViz
ros2 launch rasptank_sim sim.launch.py gui:=false   # headless
ros2 launch rasptank_sim sim.launch.py ideal_tracks:=true   # no stiction, for comparison
```

Drive and move the arm from other terminals:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p use_sim_time:=true
ros2 run rqt_joint_trajectory_controller rqt_joint_trajectory_controller --ros-args -p use_sim_time:=true
```

`use_sim_time` matters for anything that sends stamped commands. With wall-clock stamps the drive
controller can't tell when a command is out of date, so the robot may not stop by itself.

### Tracks and stiction

Each track is a belt that touches the ground along its length (Gazebo's `TrackController`), so
turning means skidding. The `track_motors` node sits between the drive controller and the belts. It
runs the robot driver's own code and settings, starting push included, then applies the friction of
each side:

| `rasptank_sim/config/track_motors.yaml` | Meaning |
|---|---|
| `static_duty` | Stiction: duty needed to start a stopped track |
| `kinetic_duty` | Running friction: duty lost while moving |

The values are placeholders, with the right track stiffer. `calibrate_tracks.py` measures them on the
robot (see the README). To try it in the simulation, launch with `raw_track_duty:=true` and run
`ros2 run rasptank_bringup calibrate_tracks.py --ros-args -p use_sim_time:=true`.

Ground friction
(`track_grip`, `track_skid`) is in `rasptank.gazebo.xacro`; tune `track_skid` until a turn on the
spot matches the robot.

The driver fights this friction with its own per-track settings in `rasptank.ros2_control.xacro`:
`min_duty`, `lowest_duty` and `start_duty`. Both sets come from tests of the robot on laminate, see
[Tracks](docs/tracks.md). Without `heading_hold` the simulated robot drives straight, but hardly turns
on the spot.

Track odometry (`/diff_drive_controller/odom`) and `/joint_states` show the commanded motion. The
robot has no encoders either, but its driver at least reports the slowest speed the tracks can do. So track odometry does not notice veering or under-turning, nor that
`heading_hold` is correcting them. The IMU does, and so does `/odometry/filtered`, which combines the
two. Launch with `heading_hold:=false` to see the robot without that correction.

### Automatic check

With the simulation running:

```bash
ros2 run rasptank_sim check_sim.py
ros2 run rasptank_sim check_obstacle.py   # restart the simulation first: it starts from the origin
```

It takes about a minute and compares Gazebo's true pose with odometry and the IMU: resting level,
gyro bias, driving straight, stopping when commands stop, turning, and arm positions. `INFO` lines
show how far it veers, under-turns, and what a slow crawl does. It exits non-zero if a check fails.
Start from a fresh launch: the robot must be at the origin.

Without a ROS install:

```bash
SIM=1 docker/run.sh colcon build --symlink-install
SIM=1 docker/run.sh bash -c 'ros2 launch rasptank_sim sim.launch.py gui:=false >/tmp/sim.log 2>&1 & ros2 run rasptank_sim check_sim.py'
```

### What the simulation does not tell you

- **Exact slip and stiction** until the friction values above are measured. The effects are
  realistic, the amounts are not.
- **Track detail.** The belts are rigid, with no tension, cleats or suspension.
- **The motor driver itself** (GPIO, PWM). Only its speed-to-duty mapping is shared.
- **Weight and balance.** All masses are estimates.

## Things to try

Scenarios 1 to 3 work in both setups. See [TESTING_SCENARIOS.md](TESTING_SCENARIOS.md).

## Troubleshooting

```bash
ros2 control list_controllers           # all should be active
ros2 control list_hardware_components
ros2 topic hz /clock                    # simulation only: is time advancing?
```
