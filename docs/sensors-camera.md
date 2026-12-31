# Camera, distance and line sensors

Settings and background of the camera, the ultrasonic distance sensor and the infrared line sensor.

## Camera

| Setting | Value | Why |
|---|---|---|
| Sensor | OV5647, on the Pi's camera connector | |
| Picture | 640 x 480, 15 per second | About 5 Mbit/s when compressed |
| JPEG quality | 70 | |
| White balance | Indoor (`AwbMode: 4`) | "Auto" made white walls blue in warm room light |
| Exposure | Automatic, limited by the frame time | 10 pictures per second would be about 25% brighter, but blurs more |

- **Over Wi-Fi, use `/camera/image_raw/compressed`.** Uncompressed video at this size and rate needs well over
  100 Mbit/s.
- For daylight outdoors, use `AwbMode: 5`.
- At the arm's middle position, the gripper hangs into the picture.

**The packaged camera library doesn't work on this Pi.** Part of it runs in a separate helper process, which crashes
before the first picture. `tools/build_libcamera_pi.sh` builds the library on the Pi, in `~/libcamera_rpi`, where the
helper isn't needed. Run it again if a system update changes the version of `ros-jazzy-libcamera`.

Settings: `src/rasptank_bringup/config/camera.yaml`.

### Lens calibration

| Measured on 2026-12-28 | Value |
|---|---|
| Focal length | 604 pixels |
| View angle | 55° across, 43° up and down |
| Error on pictures not used for the calculation | 0.27 pixels |
| Repeatability, from random halves of the 40 pictures | About 2 pixels, or 0.2° |

The result is in `src/rasptank_bringup/config/ov5647_640x480.yaml`. It is only valid for 640 x 480. Repeat it after
changing the picture size or turning the lens to focus.

To repeat it, run `tools/camera_only.sh` on the robot, and on the PC:

```bash
source /opt/ros/jazzy/setup.bash
python3 tools/calibrate_camera.py --pictures 40 --out new.yaml
```

The PC's screen shows the board, so nothing has to be printed. Move the PC: near and far, into every corner of the
picture, and tilted. Hold still each time. The panel beside the board shows what is missing.
Copy the numbers into the file above, but keep its `camera_name`. ROS warns if the name doesn't match the camera.
For a phone's camera, add `--source http://PHONE:8080/video`.

## Finding objects on the floor

`find_objects.py` finds things that stand on the floor. The lowest point of each one is where it touches the floor,
and the lens calibration, the tilt and the camera's height turn that point into a position in front of the robot.

| `method` | How it works |
|---|---|
| `floor` (default) | Learns the floor's colours from the bottom of each picture, then follows the floor upwards in every column until something else begins. Any colour of object, on several floors at once, such as wood and a rug |
| `narrow` | Finds upright things of about the size the gripper can hold: 1 to 8 cm wide and 4 to 17 cm high, of any colour, that clearly differ from what is left and right of them. Shadows, rugs and patches of light are wider or have soft edges |
| `colour` | Looks for red, green and blue |
| `both` | Both |

The floor search was developed on one real picture, with a pale green mug and a black bottle on a wooden floor with a
rug. In a first live run on the Pi it found both steadily, 4 to 5 cm too far away, with false finds at the edge of a
shadow. Since then: the lens height was measured (185 mm), the shadow rule improved, and an object must be there in 3
of 4 pictures. Live again, it put a third object at 105 cm (measured: 103 cm),
8 cm wide (9 cm). It also took the rug's edge at 84 cm for an object, because the rug gets twice as bright further
away. The search now follows gradual changes in brightness: on all six saved pictures it finds just the real objects.

On 2026-12-29 the floor search failed in a darker room: it took the edge between sunlit and shaded floor for objects
and missed a small black object and a purple sponge. `narrow` was written for that. On the saved pictures of three
scenes it finds them in all 14 pictures that show their foot; the floor search finds neither in any.
Live on 2026-12-31 it first missed a white object in shadow, 95 cm away. After an improvement it found that one and a red
object (30 mm wide, 60 cm away) steadily: 1 cm off in distance, 2 mm in width. It also reports real things that
can't be picked up, such as the leg of a cupboard. Choose it with `find_method:=narrow`.

```bash
ros2 launch rasptank_bringup bringup.launch.py find_objects:=true    # on the robot
ros2 launch rasptank_sim sim.launch.py objects:=true                 # in simulation, with four boxes to find
ros2 run rqt_image_view rqt_image_view "/objects/image compressed"   # the picture, with distances drawn in
```

| Topic | Content |
|---|---|
| `/objects` | One marker per object, in `base_footprint`: x ahead, y left, size. `ns` is `object` (floor search), `narrow` or the colour |
| `/objects/image/compressed` | The picture with the objects marked: cm ahead, and cm to the left (+) or right (-) |

- **The floor must be flat, and the object's foot visible.** With the camera level, it sees the floor from about
  50 cm ahead. Tilt it down for closer objects.
- **Errors grow quickly with distance.** 1° of tilt error is about 2 cm at 0.5 m, 9 cm at 1 m and 37 cm at 2 m.
  Objects more than 2 m away are left out.
- **What the floor search can't do:** see something behind another object, or something with the floor's own colour.
  It doesn't measure the height. Things lower than 4 cm or more than 1.4 m away are left out. The bottom of the picture
  must show floor: an object there is taken for a kind of floor. Glare and much colder light cause false finds.
- It takes about 0.1 s per picture on the Pi, and looks at 2 pictures per second. In all, about half of one of the
  Pi's four cores.
- Colours and limits are in `src/rasptank_bringup/config/find_objects.yaml`. They depend on the light. Orange and
  yellow are left out, because a wooden floor looks much the same.

In simulation, `ros2 run rasptank_sim check_objects.py` compares the result with where the boxes really are.

## Ultrasonic distance sensor

| Setting | Value |
|---|---|
| Pins | Trigger GPIO 11, echo GPIO 8 |
| Range | 0.02 to 4 m |
| Rate | 10 per second. The limit is 16, or it could hear the previous echo |
| Angle | About 15° wide (typical value, not measured) |

The sensor sends a sound pulse and holds its echo pin high until the sound returns:

```
distance = echo time × 343 m/s ÷ 2
```

The time comes from the kernel, so a busy processor doesn't affect it. By eye, it matched at 3 m and 30 cm.

| Situation | Published |
|---|---|
| Object in range | Distance in metres |
| Nothing in range | `inf` |
| Closer than 2 cm | `-inf` |
| Sensor doesn't answer | Nothing, and a warning in the log |

So a program that relies on it must also check how old the last message is. Soft, thin or angled objects may not
return an echo. The distance is measured from the sensor, not from the front of the robot.

Program: `src/rasptank_hardware/src/ultrasonic_node.cpp`. It runs as a service from power-up. See
[Raspberry Pi setup](pi-setup.md).

## Line sensor

Three infrared sensors under the front that tell a dark line from a light floor. **Not tested, and not used by the
software yet.**

| Sensor | GPIO (from Adeept's code) |
|---|---|
| Left | 20 |
| Middle | 16 |
| Right | 19 |

Still to find out: whether these pins are right, and whether a dark line reads as high or low.
