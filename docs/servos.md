# Arm and camera servos

Channels, directions, limits and calibration of the five servos, and how they start.

![Arm at the middle position](images/arm.svg)

## The five servos

| Joint | Channel | Limits | Positive moves it | At 0° | `direction` |
|---|---|---|---|---|---|
| `shoulder_pan_joint` | 0 | -55° to 55° | Left | Straight ahead | 1 |
| `shoulder_lift_joint` | 1 | -91° to 29° | Up | Upper arm 50° up, leaning forwards | 1 |
| `wrist_flex_joint` | 2 | -17° to 38° | Up | Bent 94° from the upper arm, so 44° down | -1 |
| `gripper_joint` | 3 | -45° to 45° | Open | Pads about 25 mm apart | 1 |
| `camera_tilt_joint` | 4 | -27° to 48° | Up | Level with the body | 1 |

The directions were checked on the robot by moving each joint 10° and back. The angles were measured on 2026-12-27,
and the camera's tilt on 2026-12-28.

Two settings affect direction, so take care which one you change:

- **`direction` in `rasptank.ros2_control.xacro`** changes which way the servo turns.
- **The joint's `axis` in `rasptank.urdf.xacro`** only changes what the model in RViz thinks is positive.

If the robot and RViz disagree but the servo's own direction suits you, change the axis. The limits are not
symmetrical, so if you reverse `direction`, swap and negate the limits in both files.

## From angle to pulse

The PCA9685 sends each servo a pulse 50 times a second. Its width sets the angle:

```
pulse = 1500 µs + angle × direction × 1400 µs / range_deg + offset
```

The servos don't all turn as far as they are told, so each has its own `range_deg`: how far it really turns
between 800 and 2200 µs. 126° is the value carried over from `pi_robot`.

| Joint | Turned, of what it was told | `range_deg` | `offset` |
|---|---|---|---|
| Shoulder | 96% | 121 | +359 µs |
| Wrist | 84% | 106 | 0 |
| Base rotation | 90% | 113 | -12 µs |
| Gripper | 100% | 126 | 0 |
| Camera | 96% | 121 | -137 µs |

- The model agrees with the measured shoulder and wrist angles within about 2°, and the base within about 1°.
- The pulse never goes outside 800 to 2200 µs, and the angle never outside the joint's limits. The limits are the
  range that was used before, converted to real angles.
- One step of the driver chip is about 4.9 µs, or 0.4°. That is the finest movement possible.

## Measuring the camera's tilt again

The camera measures itself, by looking at a board on the PC's screen. It needs the lens calibration, see
[Camera](sensors-camera.md). On the robot, run only `tools/camera_only.sh`. On the PC:

```bash
source /opt/ros/jazzy/setup.bash
python3 tools/measure_camera_tilt.py --tank ADDRESS --out tilt.json
python3 tools/measure_camera_tilt.py --from tilt.json --screen 4 --body 0
```

**The first command moves the camera's servo**, and the arm stays as it is. A guide beside the board says where to put
the PC. The second one needs two readings with a level: how far the screen leans back, and how far the robot's nose
points up. On 2026-12-28 it found 0.87 ± 0.01 of the angle told, 0.2° of play, and 9.4° too high at 0°. Measured again
with the new settings: 1.01 of the angle told, and level within 1° at 0°.

A ruler standing on the floor 60 cm away then gave a finer value for 0°: its marks at the height of the lens (185 mm)
must appear at the lens's own level. The camera looked 0.85° too low, so the offset went from -120 to -109 µs. With that,
a mug and a bottle come out within 1 cm of their measured distances of 61 and 59 cm. With the new offset, an object
at 103 cm came out at 105 cm.

**On 2026-12-29 the tilt had shifted**, probably because the servo had been pushed against its end of travel: the camera
looked 5° too high at 0° and 2° too high at -28°. An object 64 cm in front of the tracks, measured with a ruler, gave the
present range: its foot has to appear at the angle that follows from its distance and the height of the lens.

**On 2027-01-02 it had shifted again**, after the robot was carried: the camera looked 3° too low. A box 65 cm away seemed
to be 80 cm away and 12 cm high instead of 10 cm, and the approach refused to drive, as the ultrasonic sensor said 65 cm.
The offset went from -167 to -137 µs. **If objects seem nearer or farther than they are, check this first**, also after
carrying the robot. 1° is about 4 cm at this distance.

## Measuring a joint again

With the robot software stopped, on the robot:

```bash
python3 tools/pose_arm.py                # all five to 0°, one after the other
python3 tools/pose_arm.py park           # arm up, camera level: a good position to leave it in
python3 tools/pose_arm.py shoulder=20    # one joint slowly to 20°, the others stay
tools/release_servos.sh                  # let go: support the arm first
```

Servos that were limp switch on where they were last, or jump to 0° if that isn't known. A limp gripper opens fully. Lay a phone with a level app along the link, and subtract the tilt of the
robot's body. Compare several positions, not just one. `tools/pose_arm.py` has its own copy of the calibration at the
top, so change both.

## Starting and stopping

- **At start-up every servo switches on where it was last**, one after the other, half a second apart: camera, gripper,
  wrist, base rotation, shoulder. This keeps their starting currents from adding up. The time is `start_interval`.
- **Where it was last:** if a servo still holds, the driver asks the servo board. Otherwise it reads
  `~/.ros/rasptank_servos.txt`, where it saves the pulses at most once a second while the servos move. The limp arm
  stays where it is, so this is also right after a power cut.
- **A limp gripper starts fully open** (45°), wherever it was: dropping something is better than squashing it. If it
  still holds when the software restarts, it keeps its grip. The setting is `limp_start` in `rasptank.ros2_control.xacro`.
- **If you moved the arm by hand, it jumps back.** To start at 0° instead, delete that file. The servos also start at 0°
  if the file is missing. Keep clear of the arm in both cases.
- **Parking:** leave the arm up with `python3 tools/pose_arm.py park`. There it is out of the way of the camera and the
  ultrasonic sensor, and it is where `approach_object.py` and `pick_up.py` start from.
- **When the software stops, the servos keep holding**, so the arm doesn't drop. Release them with
  `tools/release_servos.sh`, or set `release_on_shutdown` to `true`.
- **On a restart, servos that are holding keep holding** until their turn. The driver doesn't restart the chip if
  it is already running at the right frequency.
- After a power cut, all outputs are off and the arm is limp.

## Limitations

- **Servos don't report their position.** ROS shows the commanded position, even if the arm is blocked.
- **Nothing prevents collisions.** With the shoulder low and the wrist down, the gripper can hit the front of the
  robot. The camera is safe: it fits between the two side plates of the upper arm.
- **The gripper has about 6 mm of play at the pads.** They first touch at about -35°, at the tips. Going on to -45°
  takes up the play and gives some grip, but don't leave it pushing for long.
- **The gripper can hit the floor.** With the shoulder at -77°, the wrist at 38° and the gripper partly open, the
  fingertips were about 4 mm above the floor and 85 mm in front of the tracks.
- **The camera's end of travel is at about -28°**, just below its limit. Further down its servo pushes against
  it.
- **The shoulder servo was refitted on 2026-12-29** so that the arm reaches the floor. At its centre (1500 µs) the upper
  arm is 19° above level, which is a shoulder angle of -31°. The offset keeps 0° at 50° above level.
  Measured afterwards at 0, 29, -50, -65 and -77°: within 1°.

## Dimensions

Measured from photos with a ruler on 2026-12-27, to within 2 to 5 mm.

| What | Size |
|---|---|
| Shoulder pivot above the ground | 196 mm |
| Shoulder pivot to wrist pivot | 120 mm |
| Wrist pivot to fingertips: closed, 0°, open | 156, 149, 134 mm |
| Fingers above the line through the wrist pivot | 12 mm |
| Arm, to the right of the base's axis | 6 mm |
| Base's axis, behind the front of the tracks | 64 mm |
| Camera: above the ground, in front of the base's axis, to the right | 185, 47, 12 mm |
| Camera turned to the left of where the arm points | 3° |

- **The camera turns with the base of the arm.**
- The 3° were found on 2026-12-31 (`camera_turned` in the model): an object 60 cm straight ahead, at which the arm
  pointed, seemed to be 3 cm to the right. If the camera is ever moved on its mount, repeat this.
- Each finger hangs on two parallel links, 24 mm long, so it slides sideways and a little forwards as it closes.

## Where it is set

| What | File |
|---|---|
| Channels, scales, offsets, start order | `src/rasptank_description/urdf/rasptank.ros2_control.xacro` |
| Limits, lengths, neutral angles, axes | `src/rasptank_description/urdf/rasptank.urdf.xacro` |
| Driver | `src/rasptank_hardware/src/pca9685_servo_system.cpp`, `pca9685.cpp` |
| Controllers | `src/rasptank_bringup/config/controllers.yaml` |
