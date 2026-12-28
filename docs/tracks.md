# Tracks and driving

How the track motors are driven, how their friction is compensated, and what still has to be measured.

> **The robot software has driven the real tracks on a stand, but and in short tests on the floor.** The settings
> below are new, and have only been tried in simulation. Heading hold has not been used on the robot yet.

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

## Sides and directions

Tested on the robot on 25 December 2026, on a stand at 8.0 V, one second each at 40% power:

| | Track that moves | A high | B high |
|---|---|---|---|
| Motor 1 | Left | Backwards | Forwards |
| Motor 2 | Right | Backwards | Forwards |

This is what `rasptank.ros2_control.xacro` already has: motor 1 on the left, and `reversed` set to `true` for both.
Adeept's `move.py` assumes the opposite for both side and direction, so don't copy its settings.

**Test again after changing a motor or its wiring.** Adeept's manual says that the direction differs between batches
of motors. Put the robot on a stand, tracks off the ground. This turns one motor for a second at low power, after a
3 second countdown. Run it on the Pi, with the robot software stopped, for each motor (1, 2) and pin (A, B):

```bash
sudo apt install python3-lgpio     # once
~/rasptank_ros2/tools/test_motor.py 1 A
```

If the result differs, correct `rasptank.ros2_control.xacro`:

- **A track is on the other side:** swap the three pin numbers between the two tracks.
- **A high drives the track forwards:** set `reversed` to `false` for that track. If it drives backwards, `true`.

## From speed to motor power

1. `/cmd_vel` gives a forward speed and a turn rate.
2. `heading_hold` corrects the turn rate using the gyro.
3. `diff_drive_controller` limits both and works out each track's speed.
4. `TrackDriveSystem` converts that to a direction and power:

```
duty = min_duty + (1 - min_duty) × speed / max_wheel_velocity, but at least lowest_duty
```

When a track starts or changes direction, it gets at least `start_duty` for `start_time`. This push gets it past
its stiction.

| Limit | Value |
|---|---|
| Forward speed | 0.40 m/s |
| Slowest steady speed | About 0.2 m/s. Slower commands give this speed |
| Turn rate | 4.0 rad/s, heading hold's correction included |
| Stop when commands end | After 0.5 s, then it coasts |

## Measured on the robot

On laminate, 25 December 2026, battery at 8 V, driving straight at a wall and back:

| Power | Speed | | Power | Speed |
|---|---|---|---|---|
| 35% | 0.19 m/s | | 65% | 0.45 m/s |
| 40% | 0.25 m/s | | 75% | 0.51 m/s |
| 45% | 0.30 m/s | | 85% | 0.56 m/s |
| 55% | 0.38 m/s | | | |

- At 25 to 30% it moved unevenly or stopped.
- The right track needed about 10 percentage points more power than the left to drive straight. **This changes:** later
  the same day, with heading hold keeping the robot straight, it needed between 3 points less and 1.5 points more.
- After a stop it coasted roughly 0.2 to 0.35 m from the higher speeds.

Power needed to turn the robot on one track, which also drags the other one sideways:

| Floor | Left | Right |
|---|---|---|
| Smooth plastic | 38% | 46% |
| Woven mat | About 60%, and once more than 70% | Not measured |

### Current

Measured on the bench supply at 8.00 V, 28 December 2026. These are averages: the supply updates its display about twice
a second, so short peaks don't show.

| | Total | Extra for the tracks |
|---|---|---|
| Standing, servos limp | 0.34 to 0.39 A | |
| Standing, servos holding | 0.46 A | |
| Off the ground, one track at 40% | 0.50 A | 0.12 A, left and right |
| Off the ground, one track at 60% | 0.51 / 0.55 A | 0.14 A left, 0.19 A right |
| Turning on the spot on smooth laminate, 42 / 49% power | 1.00 A at most | 0.44 to 0.51 A for both |

That is roughly 0.5 A in each motor while turning, and about 1 W of heat in the L298P. By its datasheet it loses about
2.5 V at 1 A and 3.7 V at 2 A, and allows 2 A per motor. Both motors share the chip, so more than about 1 A in each for
a long time would make it hot. Current on a rough mat, or with a blocked track, is not measured.

`tools/read_meter.py` read the supply's display through a camera:

```bash
tools/phone_login.py    # once, if the phone app asks for a login
tools/read_meter.py --source http://PHONE:8080/video --seconds 60 current.csv
```

It works with the Android app IP Webcam, or without `--source` with the laptop's camera. It is made for a supply with two
rows of four red digits, volts above amps. Give the set voltage with `--expect` if it isn't 8 V.

## Friction settings

| Setting | Meaning | Left | Right |
|---|---|---|---|
| `min_duty` | Where the line of speed against power reaches zero | 0.04 | 0.07 |
| `lowest_duty` | Below this a moving track stalls | 0.30 | 0.38 |
| `start_duty` | Reliably starts a stopped track | 0.48 | 0.56 |
| `start_time` | How long the starting push lasts | 0.10 s | 0.10 s |
| `max_wheel_velocity` | Where that line reaches full power (sprocket) | 35 rad/s | 32 rad/s |

The right track's first two values measured 0.15 and 0.40. With those, the robot pulled 5 to 6° left over 1 m, so they were
lowered. The left line fits the speeds above from 0.19 to 0.45 m/s. Real speed levels off above that. The settings suit a smooth floor
and a charged battery. To measure again, see "Track friction" in the [README](../README.md).

**Turning is not measured yet.** `wheel_separation_multiplier` in `controllers.yaml` (3.3) comes from the simulation.

## Heading hold

There are no encoders, so the software can't see that a track lags behind. The gyro can. `heading_hold` compares
the commanded turn rate with the measured one and adds a correction.

| Setting | Value | If it misbehaves |
|---|---|---|
| `kp` | 0.4 | Lower it if the robot twitches |
| `ki` | 4.0 | Lower it if the robot weaves |
| `max_correction` | 2.0 rad/s | |
| `stuck_time` | 1.0 s | 0 switches off the check below |

**Stuck check:** if a turn of at least 0.3 rad/s is commanded but the gyro sees less than 0.1 rad/s for a second, the
tracks stop. They stay stopped until the command ends. The display shows `! TRACKS STUCK` and the lights blink red
until the next drive. It can't notice a robot that is stuck while driving straight, and it needs heading hold to be on.

- It starts afresh after each stop, so small errors can add up over many stops.
- Without IMU data for 0.2 s, commands pass through uncorrected.
- It is off with mock hardware, without the IMU and during track calibration.

On laminate at 0.25 m/s, the robot was 1.7° off after 1 m and 2.7° after rolling to a stop. Asked to turn 70° on the
spot, it turned 70° left and 65° right.

**Drive at 0.2 m/s or faster.** Below that, the correction can be larger than the speed asked for, and in simulation the
tracks then stall now and then.

Turning on the spot depends on it: without the correction it falls far short.

## Where it is set

| What | File |
|---|---|
| Pins, `reversed`, friction settings | `src/rasptank_description/urdf/rasptank.ros2_control.xacro` |
| Speed limits, sprocket radius, track separation | `src/rasptank_bringup/config/controllers.yaml` |
| Heading hold | `src/rasptank_bringup/config/heading_hold.yaml` |
| Driver | `src/rasptank_hardware/src/track_drive_system.cpp`, `include/rasptank_hardware/mapping.hpp` |

The track separation (123 mm between the middles of the tracks) is measured. It is in both `controllers.yaml` and
`rasptank.urdf.xacro`, so change them together. `wheel_radius` in `controllers.yaml` stays at 22 mm, although the real
sprocket is 25 mm: the speeds in m/s were measured with it, so it is only a unit.
