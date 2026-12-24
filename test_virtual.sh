#!/usr/bin/env bash
# Shortcuts for testing without the robot. See TESTING.md.
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

for f in /opt/ros/jazzy/setup.bash "$WS/install/setup.bash"; do
  [ -f "$f" ] || { echo "Missing $f: install ROS 2 Jazzy and build first (see README.md)" >&2; exit 1; }
  source "$f"
done

case "${1:-}" in
  sim)    exec ros2 launch rasptank_sim sim.launch.py "${@:2}" ;;
  check)  exec ros2 run rasptank_sim check_sim.py ;;
  mock)   exec ros2 launch rasptank_bringup bringup.launch.py use_mock_hardware:=true "${@:2}" ;;
  # "teleop sim" when driving the simulation, plain "teleop" for mock hardware.
  teleop) exec ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true \
            -p use_sim_time:="$([ "${2:-}" = sim ] && echo true || echo false)" ;;
  *)
    echo "Usage: $0 sim [gui:=false] | check | mock | teleop [sim]"
    exit 1 ;;
esac
