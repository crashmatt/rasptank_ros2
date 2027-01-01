# RaspTank user guide

How to switch on, drive and look after the robot. For installation, settings and how the software works,
see the [README](README.md) and the [guides](docs/index.html) (open that file in a browser).

> **Not driven on the floor yet.** The tracks work on a stand, but their friction has not been measured. Do the
> first floor drive slowly, in a clear space, with someone ready to switch off the power.

## Safety

- **The arm moves by itself when the robot software starts.** All five servos go to mid-travel, one after
  the other. Keep hands, cables and faces clear.
- **It stops by itself only for what the distance sensor sees straight ahead.** It doesn't notice stairs and edges, low
  or soft objects, or anything beside or behind it. Tested in simulation only so far, so stay ready to stop it.
- **Nothing stops the arm from hitting the floor or the robot itself.** Make small moves.
- **To stop everything, switch off or unplug the power.** The arm then goes limp. It usually
  stays where it is, but it can drop if it is stretched out or holds something.

## Power

| Supply | Good for |
|---|---|
| 5 V, 3 A USB-C charger with a **short, thick cable** | Bench work: everything except driving, with light arm movements |
| Battery | Tracks, and the arm under load |

Use one or the other, not both.

- **Unplug the battery after every session.** The power switch doesn't disconnect it from the track motor driver.
- **On a USB supply with the switch off, the tracks may still move**, only weaker. Treat them as live.

**The robot can't measure its battery.** Put a LiPo alarm on the pack's balance plug, set to 3.5 V per
cell, and disconnect the pack after every session. The low-voltage warning on the robot is about the
Pi's own 5 V supply. It does not protect the battery.

## Switching on

1. Clear the space around the arm and connect the power.
2. Wait about a minute. The display comes on, and the lights turn dim blue.
3. Read the robot's address from the top line of the display.

The arm stays limp until you start the robot software.

### Display

| Line | Meaning |
|---|---|
| `192.168.x.x` | The robot's address. `No network` means it isn't connected |
| `Wi-Fi: good / fair / weak` | Signal strength |
| `Robot: running / stopped` | Whether the robot software is running |
| `Distance: 0.33 m` | Distance to whatever is in front. `clear`: nothing within 4 m. `--`: no reading |
| `CPU: 54 C` | Processor temperature. Changes to `! LOW VOLTAGE`, `! TRACKS STUCK` or `! HOT` as a warning |

### Lights

| Lights | Meaning |
|---|---|
| Dim blue | On, robot software not running |
| Dim green | Robot software running |
| Blinking amber on one side | Turning to that side |
| Blinking red | Low supply voltage, tracks stuck, or processor too hot. Check the display |

## Starting the robot software

You need a PC with ROS 2 set up as described in the README, on the same network as the robot.

**In a first terminal**, log in to the robot, using the address on its display:

```bash
ssh ubuntu@<robot address>
```

Then start the software there:

```bash
cd ~/rasptank_ros2
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch rasptank_bringup bringup.launch.py rviz:=false
```

The servos switch on one by one where the arm was left, and the lights turn green. After a power-off the gripper opens
fully, so **anything still in it drops**. If you moved the arm by hand, it
jumps back to where it was: see [Starting and stopping](docs/servos.md#starting-and-stopping). **Leave the robot still for 20 seconds**,
so it can calibrate its motion sensor.

Leave this terminal open. Ctrl+C in it stops the robot software.

## Controlling it from the PC

In **every new terminal on the PC**, first run this in the `rasptank_ros2` folder:

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
```

### Drive

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true \
  -p speed:=0.25 -p turn:=1.0
```

Click in that terminal and **hold** a key:

| Key | Action |
|---|---|
| `i` / `,` | Forwards / backwards |
| `j` / `l` | Turn left / right on the spot |
| `u` / `o` | Forwards, curving left / right |
| `k` | Stop |
| `z` / `q` | 10% slower / faster. Press `k` first: these also repeat the last movement |

The robot stops by itself about half a second after the last command, so letting go of the key stops it.
This command starts at 0.25 m/s. The robot can't go steadily slower than about 0.2 m/s, and
the limit is 0.4 m/s. After it stops it rolls on a little, so leave it room.

About 60 cm before an obstacle it slows down, and it stops about 25 to 30 cm away. It can still turn and reverse
there. If it won't drive forwards, look at the distance on the display: something may be in front of the sensor, such
as the lowered gripper, or there may be no reading (`--`).

### Arm, gripper and camera tilt

```bash
ros2 run rqt_joint_trajectory_controller rqt_joint_trajectory_controller
```

Choose `/controller_manager` and a controller, press the round power button, then move the sliders.

| Controller | Joint | Range | Positive moves it |
|---|---|---|---|
| `arm_controller` | `shoulder_pan_joint` | -55° to 55° | Left |
| | `shoulder_lift_joint` | -91° to 29° | Up |
| | `wrist_flex_joint` | -17° to 38° | Up |
| `gripper_controller` | `gripper_joint` | -45° to 45° | Open |
| `camera_tilt_controller` | `camera_tilt_joint` | -27° to 48° | Up, 0 is level |

![Side views of the arm: names of its parts, and the angles measured from level](docs/images/arm-names.svg)

The **upper arm** runs from the shoulder joint to the wrist joint, and the **gripper** from the wrist joint to the
fingertips. Shoulder angles count from the middle position, not from level: at -50° the upper arm is level.

The sliders are in radians: 0.1 is about 6°, and 0 is the middle position. There, the shoulder leans
forwards 50° up and the gripper points 44° down. **With the shoulder low, the gripper can hit the front of
the robot or things on the floor.**

### Watch the camera

```bash
ros2 run rqt_image_view rqt_image_view "/camera/image_raw compressed"
```

Type the topic exactly like that, with a space before `compressed` and the quotes. At the middle
position the gripper blocks part of the picture; raise the shoulder to clear it.

To use the camera without the arm or tracks, run this on the robot instead of the robot software:

```bash
~/rasptank_ros2/tools/camera_only.sh
```

### See the robot in 3D

```bash
rviz2 -d src/rasptank_description/rviz/drive.rviz
```

The position shown is an estimate from the motor commands and the motion sensor. It doesn't notice a
blocked or spinning track.

## Switching off

1. Stop the robot software with Ctrl+C. **The arm keeps holding its position**, which wears the servos
   and drains the battery.
2. Support the arm, then on the robot run:
   ```bash
   ~/rasptank_ros2/tools/release_servos.sh
   ```
3. Shut the robot down. Pulling the power while it runs can damage its memory card.
   ```bash
   sudo poweroff
   ```
4. The display shows `SHUTDOWN`. That appears at the start of the shutdown, so wait until the green light on the Pi
   stops flashing, then disconnect the power. The coloured lights may stay on until then.

## Trying it without the robot

The simulation runs on the PC alone, with the same controls:

```bash
ros2 launch rasptank_sim sim.launch.py
```

Add `-p use_sim_time:=true` to the end of the drive command:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true \
  -p speed:=0.25 -p turn:=1.0 -p use_sim_time:=true
```

For the arm window, add `--ros-args -p use_sim_time:=true`. **Don't run the simulation while the real robot
software is running**: both would follow the same commands.

## If something goes wrong

| Problem | Try this |
|---|---|
| `! TRACKS STUCK` | The robot was told to turn but didn't, so the tracks were stopped. Let go of the keys, check for something jammed, then try again |
| `! LOW VOLTAGE` | On USB: use a shorter, thicker cable, or move the arm less. On battery: stop and charge it |
| `No network`, or the PC can't log in | Move closer to the router and wait a minute. Restart the robot if it doesn't come back |
| `Distance: --` for more than a minute after switching on | On the robot: `sudo systemctl restart rasptank-ultrasonic`. Check the sensor's cable |
| Display or lights stay off, but you can log in | `sudo systemctl restart rasptank-display rasptank-leds` |
| Robot software stops at once with an IMU error | Check the motion sensor's cable. To run without it, add `use_imu:=false` |
| PC receives no video or data | Allow the robot through the PC's firewall: `sudo ufw allow from <robot address> proto udp` |
| Camera window is blank | Check the topic: `"/camera/image_raw compressed"`, with a space |
| Position in RViz is wrong after carrying the robot | Expected: it sees turns, but not being moved to another place. Restart the robot software |
| Robot doesn't drive straight | Run the track calibration, "Track friction" in the README |

To see why a power-up service failed: `journalctl -b -u rasptank-display` (or `rasptank-leds`,
`rasptank-ultrasonic`).
