#!/bin/bash
# Starts the status display, the status LEDs and the ultrasonic rangefinder at power-up. Run on the Pi, after building
# the code, and again after changing ROS_DOMAIN_ID.
# Also restarts them when the tank's network address changes (rasptank-netwatch).
# To remove them: sudo systemctl disable --now rasptank-netwatch rasptank-display rasptank-leds rasptank-ultrasonic
set -eo pipefail
cd "$(dirname "$0")/.."
W=$PWD
DISPLAY_BIN=$W/install/rasptank_bringup/lib/rasptank_bringup/status_display.py
LEDS_BIN=$W/install/rasptank_bringup/lib/rasptank_bringup/status_leds.py
RANGE_BIN=$W/install/rasptank_hardware/lib/rasptank_hardware/ultrasonic_node
for f in "$DISPLAY_BIN" "$LEDS_BIN" "$RANGE_BIN"; do
  [ -x "$f" ] || { echo "Build the code first: $f is missing"; exit 1; }
done

dpkg -s python3-rpi-ws281x >/dev/null 2>&1 || sudo apt-get install -y python3-rpi-ws281x

# install_unit <name> <description> <program> <extra [Service] lines>
install_unit() {
  sudo tee "/etc/systemd/system/$1.service" >/dev/null <<U
[Unit]
Description=$2

[Service]
User=$(id -un)
Environment=ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
$4
ExecStart=/bin/bash -c 'source /opt/ros/jazzy/setup.bash && source "$W/install/setup.bash" && exec "$3"'
Restart=on-failure
RestartSec=5

[Install]
WantedBy=multi-user.target
U
}

# The display only needs data from this machine, so it stays off the network.
# Deliberately no low CPU priority (Nice): on a busy processor it could be paused while holding the
# I2C bus and hold up the IMU. The script itself gives way by sending little, with pauses.
install_unit rasptank-display "RaspTank status display" "$DISPLAY_BIN" \
  "Environment=ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"

# Starts as root to open the LED hardware, then switches to the normal user by itself.
install_unit rasptank-leds "RaspTank status LEDs" "$LEDS_BIN" \
  "User=root
Environment=ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"

# ROS only uses the networks that are up when a node starts, so give the Wi-Fi up to 30 s.
# bringup.launch.py doesn't start its own ultrasonic node while this service is on.
install_unit rasptank-ultrasonic "RaspTank ultrasonic rangefinder" "$RANGE_BIN" \
  "ExecStartPre=/bin/bash -c 'for i in {1..30}; do ip route get 192.0.2.1 >/dev/null 2>&1 && break; sleep 1; done'"

# Restarts the three above when an address changes, such as after unplugging the network cable.
install_unit rasptank-netwatch "RaspTank restart on network change" "$W/tools/restart_on_network_change.sh" \
  "User=root"

# Ubuntu deletes a user's shared memory when their last login ends. ROS uses it between programs on the same
# machine, so without this the display loses the distance as soon as somebody logs out.
sudo mkdir -p /etc/systemd/logind.conf.d
printf '[Login]\nRemoveIPC=no\n' | sudo tee /etc/systemd/logind.conf.d/rasptank.conf >/dev/null
sudo systemctl restart systemd-logind

sudo systemctl daemon-reload
sudo systemctl enable rasptank-display rasptank-leds rasptank-ultrasonic rasptank-netwatch
sudo systemctl restart --no-block rasptank-display rasptank-leds rasptank-ultrasonic rasptank-netwatch
