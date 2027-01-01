# Design notes and status

What has been tested, what is still an estimate, and why things were built this way.

## Tested or not

| Part | On the robot | Notes |
|---|---|---|
| Pi, ROS, Wi-Fi | ✅ | |
| Servos and their directions | ✅ | One joint at a time, light load |
| IMU, mounting and offsets | ✅ | Offsets are a first estimate |
| Camera | ✅ | Lens and tilt angle calibrated |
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
| Turning slip (`wheel_separation_multiplier`) | 3.3, a guess | Compare a commanded with a measured turn |
| Distance sensor to the front of the tracks | Level with it, by eye | Ruler. Needed for stopping at obstacles |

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
2. Battery monitor with an INA228, see [below](#battery-monitor-plan).
3. Line sensor.
4. Picking up on the robot: it lifted a 100 mm high cardboard box on 2026-12-31, after five failed attempts. Still to try: low objects, soft ones such as a sponge, a second try after a miss, and other floors. A push moved it between 0 and 12 cm.
5. Trying the floor search of `find_objects` while driving, and on other floors. Standing still on wood and a rug, it works.
6. Optical flow from the camera, to follow the object while driving and to measure real movement. Encoders on the tracks
   would also allow driving slowly.
7. Front lighting, away from the lens and with a diffuser: objects in shadow, also in the robot's own, are hard to see.
8. Trying the faster approach on the robot: one drive to about 20 cm, and waiting only until it stands still. In the
   simulation it takes 15 to 21 s instead of 28 s.
9. Trying the camera's check after a pick-up on the robot (is anything of the object's colour left on the floor?). It works in the simulation. Seeing the object in the gripper would be surer still.

## Battery monitor plan

Not built yet. The limits are starting values for the 2S LiPo pack, to be checked on the bench supply.

**Wiring:** INA228 in the battery's positive wire, powered from 3.3 V, I2C address `0x41`.
Its `ALERT` pin goes to **GPIO 24** (header pin 18), pulled up to 3.3 V, never to 5 V or the battery.

| Level | Pack voltage | Who acts | Action |
|---|---|---|---|
| Warning | Below 7.4 V, averaged | Robot software | Warn on the display and LEDs |
| Stop | Below 7.0 V for 5 s | Robot software | Stop the tracks, keep warning |
| Shutdown | Below 6.6 V for 3 s | `ALERT` pin and Linux | Shut the Pi down cleanly, even if ROS isn't running |

- **Pi side:** `dtoverlay=gpio-shutdown,gpio_pin=24,active_low=1,gpio_pull=up,debounce=3000`.
  The long debounce ignores short dips when the motors start. Check that it really waits 3 s.
- **Chip side:** set the undervoltage limit `BUVL` (register `0x0F`, 3.125 mV per step) to 2112 for 6.6 V.
  Leave the alert unlatched, so a short dip clears by itself.
- **The limit is lost whenever the chip loses power**, and its default of 0 never alerts. A small service, separate
  from ROS, sets it at every start and reads it back. If that fails, the display must say so.
- **USB power without a battery** reads about 0 V. The service sets the limit only after seeing more than 6.8 V, and
  clears it if the voltage drops below 4 V, before the 3 s are over.
- **What it can't do:** it sees the whole pack, not each cell, and a shut-down Pi still leaves the pack connected.
  A balance-lead alarm is still needed, and the pack must be unplugged.

**Tests on the bench supply:** lower the voltage slowly through each level, check that a dip under 3 s is ignored,
repeat with ROS stopped, and start on USB power alone.
