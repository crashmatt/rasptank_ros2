# Raspberry Pi setup

How the robot's Pi is configured, and why. For the installation steps, see "On the robot" in the
[README](../README.md).

## System

| | |
|---|---|
| System | Ubuntu Server 24.04, 64-bit |
| ROS | Jazzy, `ros-jazzy-ros-base` plus the packages this project needs |
| User | `ubuntu`, login by SSH key |
| Code | `~/rasptank_ros2`, cloned from GitHub |
| Camera library | `~/libcamera_rpi`, built on the Pi |

## Hardware settings

In `/boot/firmware/config.txt`:

| Line | Why |
|---|---|
| `dtparam=i2c_arm=on` | IMU, servo driver and display |
| `dtparam=spi=off` | SPI would take GPIO 8, the ultrasonic echo pin |

Changes take effect after a restart.

## Permissions

The user must be in these groups:

| Group | Gives access to |
|---|---|
| `dialout` | `/dev/gpiochip0`: motors and ultrasonic sensor |
| `i2c` | `/dev/i2c-1`. Installing `i2c-tools` creates this group |
| `video` | Camera |

The LEDs need administrator rights. Their service takes care of that.

## Services

`tools/install_services.sh` installs four programs that start at power-up, whether or not the robot software runs:

| Service | Does |
|---|---|
| `rasptank-display` | Status display |
| `rasptank-leds` | Status lights |
| `rasptank-ultrasonic` | Publishes the distance |
| `rasptank-netwatch` | Restarts the other three when the robot's network address changes |

```bash
systemctl status rasptank-display              # is it running?
journalctl -b -u rasptank-ultrasonic           # its log since power-up
sudo systemctl disable --now rasptank-leds     # turn it off for good
```

- The robot software itself does **not** start at power-up, because it moves the arm.
- The ultrasonic service waits up to 30 s for the network. ROS only uses networks that are up when a program starts.
- That is why `rasptank-netwatch` restarts the other three, for example when you unplug the network cable. The display
  goes blank for a few seconds. It doesn't restart the robot software: stop and start that yourself.
- The install script also sets `RemoveIPC=no`, in `/etc/systemd/logind.conf.d/rasptank.conf`. Without it, the display
  loses the distance when somebody logs out.
- Only one program can use the ultrasonic pins. So `bringup.launch.py` doesn't start its own copy while the
  service runs.
- After changing `ROS_DOMAIN_ID`, run the install script again.

## Network

- The robot and the PC must be on the same network, with the same `ROS_DOMAIN_ID` (0 unless you change it).
- **PC firewall:** `ufw` blocks data from the robot until you allow it:
  `sudo ufw allow from <robot address> proto udp`.
- Wi-Fi and Ethernet have different addresses. Reserve the Wi-Fi address in your router, so that it doesn't change.
- The Pi 4 supports 2.4 and 5 GHz. 5 GHz is faster, 2.4 GHz reaches further. For 5 GHz, the Wi-Fi country must be set.

**Add a Wi-Fi network** for another location. This asks for the name and password, and works from the next restart:

```bash
sudo python3 tools/add_wifi.py
```

Without internet, the Pi's clock is wrong after power-up, and the robot ignores drive commands. Set it from the PC
before starting the robot software: `ssh ubuntu@<robot address> "sudo date -s @$(date +%s.%N)"`.

## Updating the robot

```bash
cd ~/rasptank_ros2 && git pull
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-skip rasptank_sim
sudo systemctl restart rasptank-display rasptank-leds rasptank-ultrasonic
```

If `tools/install_services.sh` itself changed, run it again too.
