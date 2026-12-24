#!/bin/bash
# Switches off the arm and camera servos, which otherwise keep holding after the robot software stops.
# Run on the Pi. SUPPORT THE ARM FIRST: it drops when the shoulder lets go.
if pgrep -f 'lib/controller_manager/ros2_control_node' >/dev/null; then
  echo "Stop the robot software first (Ctrl+C where it runs)."
  exit 1
fi
read -r -p "Support the arm, then press Enter to release it (Ctrl+C to cancel) "
# Camera, gripper, wrist, base rotation, shoulder. Bit 4 of LEDn_OFF_H switches a PCA9685 output off.
for channel in 4 3 2 0 1; do
  i2cset -y 1 0x40 $((0x09 + 4 * channel)) 0x10 || exit 1
  sleep 0.3
done
echo "Servos released."
