#!/bin/bash
# Builds libcamera on the Pi, into ~/libcamera_rpi, where bringup.launch.py looks for it.
#
# The packaged ros-jazzy-libcamera finds the camera but fails to start it: its image processing
# module ends up in a separate helper process, which crashes ("A list of V4L2 controls requires a
# ControlInfoMap"). A local build runs it in-process. Takes about 10 minutes.
#
# Run it again if an upgrade changes the version of ros-jazzy-libcamera, as the two must match.
set -eo pipefail
PREFIX=${1:-$HOME/libcamera_rpi}
VERSION=$(dpkg-query -W -f '${Version}' ros-jazzy-libcamera | cut -d- -f1)
SRC=$(mktemp -d "$HOME/libcamera_build.XXXX")
echo "Building libcamera $VERSION into $PREFIX"
sudo apt-get install -y git meson ninja-build pkg-config libyaml-dev python3-yaml python3-ply \
  python3-jinja2 libssl-dev openssl libudev-dev libboost-dev
git -c advice.detachedHead=false clone -q --depth 1 -b "v$VERSION" \
  https://git.libcamera.org/libcamera/libcamera.git "$SRC/libcamera"
cd "$SRC/libcamera"
meson setup build --prefix="$PREFIX" --libdir=lib --buildtype=release \
  -Dpipelines=rpi/vc4 -Dipas=rpi/vc4 -Dcam=disabled -Dqcam=disabled -Dgstreamer=disabled \
  -Dlc-compliance=disabled -Ddocumentation=disabled -Dtest=false -Dpycamera=disabled \
  -Dtracing=disabled -Dv4l2=disabled
ninja -C build install
rm -rf "$SRC"
echo "Done: $(ls "$PREFIX"/lib/libcamera.so.*.*.*)"
