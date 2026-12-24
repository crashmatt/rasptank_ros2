#!/bin/bash
# Runs only the camera on the Pi: no servos, no tracks. Ctrl+C stops it.
set -e
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export LD_LIBRARY_PATH=$HOME/libcamera_rpi/lib:$LD_LIBRARY_PATH
exec /opt/ros/jazzy/lib/camera_ros/camera_node --ros-args -r __node:=camera \
  --params-file src/rasptank_bringup/config/camera.yaml
