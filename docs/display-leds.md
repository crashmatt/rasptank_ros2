# Display and lights

How the status display and the RGB LEDs work. What they show is explained in the [user guide](../USER_GUIDE.md).

## Display

| | |
|---|---|
| Type | SSD1306, 128 x 64 pixels, I2C address `0x3c` |
| Program | `src/rasptank_bringup/scripts/status_display.py` |
| Updates | Once a second |
| Load | About 5% of one processor core |

**It must not hold up the IMU**, which shares the I2C bus. A full picture takes about 0.13 s to send, as long as six
IMU readings. So the program sends only what changed, 16 bytes at a time, with a 10 ms pause after each piece.

| Measured on the robot | IMU rate | Longest gap between readings |
|---|---|---|
| No display | 50 Hz | 20.2 ms |
| Status display running | 50 Hz | 20.2 ms |
| Constant full redraws, processor fully loaded | 50 Hz | 26.9 ms |

Its processor priority is normal on purpose. In one test at the lowest priority, an IMU reading stalled for 160 ms.
The likely cause is that the program was paused while holding the bus, though it didn't happen again in longer tests.

It switches the display off when it stops, so old information is never left on it. When the whole robot shuts down, it
leaves `SHUTDOWN` on the display instead, which should stay until the power is switched off (not tried on the robot yet).

## RGB LEDs

| | |
|---|---|
| Type | 6 WS2812 LEDs in one chain, data on GPIO 12 |
| Program | `src/rasptank_bringup/scripts/status_leds.py` |
| Load | About 2% of one processor core |
| Brightness | Limited to half, about 0.2 A for all six |

Order in the chain, starting from 1:

| | Front | Middle | Back |
|---|---|---|---|
| Left side | 1 | 2 | 3 |
| Right side | 6 | 5 | 4 |

The LEDs need very exact timing, which the Pi's PWM and DMA hardware provide. Opening that hardware takes administrator
rights. The program starts as `root`, opens the LEDs, then switches to the normal user before using ROS. ROS programs
run by `root` and by a normal user could not exchange data reliably.

It uses DMA channel 10. **Never change that to channel 5**, which can damage the data on the SD card.

### Colours from your own program

Publish `std_msgs/ColorRGBA` to `/leds/left` or `/leds/right` at least twice a second. `a` is the brightness. Run this on
the robot, as colours from other computers are ignored:

```bash
ros2 topic pub -r 10 /leds/right std_msgs/msg/ColorRGBA "{r: 0.5, g: 0.0, b: 0.5, a: 1.0}"
```

Warnings are always shown over your colours. When you stop sending, the lights go back to the robot's state.
