# Hardware and wiring

What is connected where: boards, connectors, pins, addresses and power.

Pin numbers are BCM (GPIO) numbers unless they say "header pin". Connector details come from Adeept's
circuit diagram (`Circuit-Schematic-Adeept_Robot-HAT.pdf`, in the kit's tutorial download).

![Wiring overview](images/wiring.svg)

## Parts

| Part | Type | Connected to |
|---|---|---|
| Computer | Raspberry Pi 4 Model B, 8 GB | |
| Driver board | Adeept Robot HAT | Pi's 40-pin header |
| Track motors | 2 DC gear motors, no encoders | L298P motor driver on the HAT |
| Servos | 5: base rotation, shoulder, wrist, gripper, camera tilt | PCA9685 servo driver on the HAT |
| Motion sensor (IMU) | MPU6050 | I2C |
| Display | SSD1306 OLED, 128 x 64 | I2C |
| Distance sensor | Ultrasonic, trigger and echo pins | GPIO |
| Lights | 6 WS2812 RGB LEDs in one chain | GPIO |
| Line sensor | 3 infrared sensors | GPIO. Not used by the software yet |
| Camera | OV5647 | Pi's camera connector |

## Names of the arm's parts

![Side views of the arm: names of its parts, and the angles measured from level](images/arm-names.svg)

| Name | What it is |
|---|---|
| Base | Turns the whole arm left and right |
| Shoulder joint | Raises and lowers the upper arm. 0° is 50° above level, so -50° is level |
| Upper arm | Shoulder joint to wrist joint, 120 mm |
| Wrist joint | Tilts the gripper. At 0° the gripper is bent 94° from the upper arm |
| Gripper | Wrist joint to fingertips, 134 mm open to 156 mm closed |

The right-hand picture is calculated. On the robot, the same pose came within about 1 cm of it. The shoulder's software
limit is -91°, 41° below level. Channels, limits and calibration are in [Arm and camera servos](servos.md).

## GPIO pins

| GPIO | Header pin | Used for | Direction |
|---|---|---|---|
| 2, 3 | 3, 5 | I2C data and clock | |
| 4 | 7 | Motor 1 enable (PWM) | Out |
| 26, 21 | 37, 40 | Motor 1 direction A, B | Out |
| 17 | 11 | Motor 2 enable (PWM) | Out |
| 27, 18 | 13, 12 | Motor 2 direction A, B | Out |
| 11 | 23 | Ultrasonic trigger | Out |
| 8 | 24 | Ultrasonic echo | In |
| 12 | 32 | RGB LED data | Out |
| 20, 16, 19 | 38, 36, 35 | Line sensor left, middle, right (from Adeept's code, not tested) | In |
| 5, 6, 13 | 29, 31, 33 | Switched outputs Port1, Port2, Port3 | Not used |
| 14, 15 | 8, 10 | Serial port connector | Not used |
| 7, 9, 10, 22, 23, 24, 25 | 26, 21, 19, 15, 16, 18, 22 | Free | |

GPIO 8 and 11 also belong to the SPI bus, so **SPI must be off** or the ultrasonic sensor can't use them.
See [Raspberry Pi setup](pi-setup.md).

Motor 1 is the left track and motor 2 the right. Both drive forwards with B high. Tested on the robot, see
[Tracks](tracks.md).

## I2C devices

All on bus 1 (`/dev/i2c-1`), at the default 100 kHz.

| Address | Device |
|---|---|
| `0x3c` | Display |
| `0x40` | PCA9685 servo driver |
| `0x68` | MPU6050 |
| `0x70` | Also the PCA9685: its shared "all call" address, not another device |

`i2cdetect -y 1` lists them without moving anything. When adding a device, avoid these addresses. An INA260 or
INA219 battery sensor defaults to `0x40`, which would clash with the servo driver.

The IMU is read 50 times a second, so anything else on this bus must keep its transfers short.

## HAT connectors

| Connector | Pin 1 | Pin 2 | Pin 3 | Pin 4 | Pin 5 |
|---|---|---|---|---|---|
| Vin (battery) | GND | + | | | |
| Servo 0 to 15 | Signal | 5 V | GND | | |
| MPU6050 | 3.3 V | GND | SCL | SDA | |
| IIC (display) | 3.3 V | GND | SCL | SDA | |
| Ultrasonic | GND | Echo (GPIO 8) | Trigger (GPIO 11) | 5 V | |
| WS2812 | GND | 5 V | Data (GPIO 12) | | |
| Tracking (line sensor) | GND | GPIO 19 | GPIO 16 | GPIO 20 | 3.3 V |

- **Check the battery polarity with a meter** before connecting a new pack. Don't rely on wire colours.
- The ultrasonic echo goes straight to the Pi, which only tolerates 3.3 V. If you replace that sensor, use one
  with a 3.3 V output.
- In the circuit diagram, motor 1 is connector `motorB` and motor 2 is `motorA`. Adeept's code uses the letters the
  other way round, so this guide uses numbers.

## Power

![Power paths](images/power.svg)

The battery feeds the motor driver directly. A 5 V, 5 A regulator (GS2678) makes 5 V for the Pi, servos and
LEDs. Adeept gives 15 V as the limit for Vin, and measured peaks of about 3.75 A at 7.4 V. A 2S pack
(8.4 V full) fits.

**The power switch doesn't isolate the battery.** According to the circuit diagram:

| Switch | Pi, servos, LEDs | Track motor driver |
|---|---|---|
| ON | Battery, through the regulator | Battery |
| OFF, battery connected | Not from the battery | **Still connected to the battery** |
| OFF, 5 V supply connected | 5 V supply | **5 V supply**, through a diode |

- **Unplug the battery after every session.** With the switch off, the motor driver can still drain it.
- **The tracks may move on a USB supply** when the switch is off. The motor driver then gets roughly 4.5 V.
  This comes from the diagram and has not been measured, so treat the tracks as live.
- Don't power the robot from a USB supply and the battery together with the switch on.

**Servos and Pi share the same 5 V.** Servo peaks can pull the Pi's supply down. With a long USB-C cable, starting
five servos caused a low-voltage warning. With a short one it didn't, on the same 65 W charger.

There is **no battery voltage sensor**. The Pi only warns when its own 5 V supply drops below about 4.6 V.
