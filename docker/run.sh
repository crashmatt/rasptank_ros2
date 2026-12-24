#!/usr/bin/env bash
# Run a command inside the Jazzy build image with the workspace mounted at /ws.
# Usage: docker/run.sh colcon build --symlink-install
#        docker/run.sh bash
set -euo pipefail
WS="$(cd "$(dirname "$0")/.." && pwd)"
IMAGE=rasptank_ros2:jazzy
docker image inspect "$IMAGE" >/dev/null 2>&1 || docker build -t "$IMAGE" "$WS/docker"
mkdir -p "$WS/build" "$WS/install" "$WS/log"
TTY=(); [ -t 0 ] && TTY=(-it)
exec docker run --rm "${TTY[@]}" --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$WS:/ws" -w /ws "$IMAGE" \
  bash -c 'source /opt/ros/jazzy/setup.bash; [ -f install/setup.bash ] && source install/setup.bash; "$@"' _ "$@"
