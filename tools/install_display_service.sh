#!/bin/bash
# Shows the robot's status on its display from power-up. Run on the Pi, after building the code.
# To remove it: sudo systemctl disable --now rasptank-display
set -eo pipefail
cd "$(dirname "$0")/.."
W=$PWD
SCRIPT=$W/install/rasptank_bringup/lib/rasptank_bringup/status_display.py
[ -x "$SCRIPT" ] || { echo "Build the code first: $SCRIPT is missing"; exit 1; }
sudo tee /etc/systemd/system/rasptank-display.service >/dev/null <<U
[Unit]
Description=RaspTank status display

[Service]
User=$(id -un)
# Only needs data from this machine, so stay off the network
Environment=ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
ExecStart=/bin/bash -c 'source /opt/ros/jazzy/setup.bash && source "$W/install/setup.bash" && exec "$SCRIPT"'
Restart=on-failure
RestartSec=5
# Deliberately no low CPU priority (Nice): on a busy processor it could be paused while holding the
# I2C bus and hold up the IMU. The script itself gives way by sending little, with pauses.

[Install]
WantedBy=multi-user.target
U
sudo systemctl daemon-reload
sudo systemctl enable rasptank-display
sudo systemctl restart rasptank-display
