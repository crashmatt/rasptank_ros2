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
