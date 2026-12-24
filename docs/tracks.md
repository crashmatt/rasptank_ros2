# Tracks and driving

How the track motors are driven, how their friction is compensated, and what still has to be measured.

> **The real track motors have not been run with this software yet.** Everything on this page about their
> behaviour comes from the simulation and from older code.

## Motor driver

| Motor | Enable (PWM) | Direction A | Direction B | HAT connector |
|---|---|---|---|---|
| 1 | GPIO 4 | GPIO 26 | GPIO 21 | `motorB` |
| 2 | GPIO 17 | GPIO 27 | GPIO 18 | `motorA` |

The enable pin gets a 1 kHz PWM signal that sets the power (the "duty", 0 to 1). With enable on:

| A | B | Motor |
|---|---|---|
| High | Low | Turns one way |
| Low | High | Turns the other way |
| Low | Low | Stopped |

The board pulls all six pins high. So when no software controls them, both direction pins of a motor
should be high together, which brakes the motor rather than driving it.

## Sides and directions: not known yet

**Don't rely on the software's left, right or forwards until this has been tested.** The sources disagree:

| Question | The software assumes | Same in | Different in |
|---|---|---|---|
| Which track is motor 1? | Left | `pi_robot`; Adeept's manual with the circuit diagram | Adeept's `move.py`: right |
| Which way is forwards? | B high (`reversed` is `true`), both motors | `pi_robot` | Adeept's `move.py`: A high |

Adeept's manual also says that the direction differs between batches of motors.

**Test it with the robot on a stand**, tracks off the ground. This turns one motor for a second at low power, after a
3 second countdown. Run it on the Pi, with the robot software stopped, for each motor (1, 2) and pin (A, B):

```bash
sudo apt install python3-lgpio     # once
~/rasptank_ros2/tools/test_motor.py 1 A
```

Then fill in the result:

| | Track that moves | Direction with A high |
|---|---|---|
| Motor 1 | *to be tested* | *to be tested* |
| Motor 2 | *to be tested* | *to be tested* |

Then correct `rasptank.ros2_control.xacro`:

- **A track is on the other side:** swap the three pin numbers between the two tracks.
- **A high drives the track forwards:** set `reversed` to `false` for that track. If it drives backwards, `true`.

## From speed to motor power

1. `/cmd_vel` gives a forward speed and a turn rate.
2. `heading_hold` corrects the turn rate using the gyro.
3. `diff_drive_controller` limits both and works out each track's speed.
4. `TrackDriveSystem` converts that to a direction and power:

```
duty = min_duty + (1 - min_duty) × speed / max_wheel_velocity
```

When a track starts or changes direction, it gets at least `start_duty` for `start_time`. This push gets it past
its stiction.

| Limit | Value |
|---|---|
| Forward speed | 0.20 m/s |
| Turn rate | 2.0 rad/s (115° per second) |
| Stop when commands end | After 0.5 s |

## Friction settings

The two tracks have a lot of stiction, and not the same amount. Each has its own settings:

| Setting | Meaning | Now, both tracks |
|---|---|---|
| `min_duty` | Lowest power that keeps a moving track going | 0.20 |
| `start_duty` | Power that reliably starts a stopped track, plus a margin | 0.40 |
| `start_time` | How long the starting push lasts | 0.10 s |
| `max_wheel_velocity` | Sprocket speed at full power | 10 rad/s |

**These are placeholders until measured.** `calibrate_tracks.py` measures the first two on the floor, using the gyro to
detect movement. See "Track friction" in the [README](../README.md).

## Heading hold

There are no encoders, so the software can't see that a track lags behind. The gyro can. `heading_hold` compares
the commanded turn rate with the measured one and adds a correction.

| Setting | Value | If it misbehaves |
|---|---|---|
| `kp` | 0.4 | Lower it if the robot twitches |
| `ki` | 2.0 | Lower it if the robot weaves |
| `max_correction` | 0.8 rad/s | |

- It starts afresh after each stop, so small errors can add up over many stops.
- Without IMU data for 0.2 s, commands pass through uncorrected.
- It is off with mock hardware, without the IMU and during track calibration.

In simulation, with guessed friction, veering over 0.6 m went from 10° to 2.4° with heading hold alone, and
to about 0° with tuned tracks as well.

## Where it is set

| What | File |
|---|---|
| Pins, `reversed`, friction settings | `src/rasptank_description/urdf/rasptank.ros2_control.xacro` |
| Speed limits, sprocket radius, track separation | `src/rasptank_bringup/config/controllers.yaml` |
| Heading hold | `src/rasptank_bringup/config/heading_hold.yaml` |
| Driver | `src/rasptank_hardware/src/track_drive_system.cpp`, `include/rasptank_hardware/mapping.hpp` |

The sprocket radius (22 mm) and track separation (135 mm) are estimates. They are in both `controllers.yaml` and
`rasptank.urdf.xacro`, so change them together.
