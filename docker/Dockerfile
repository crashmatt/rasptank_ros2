# Headless ROS 2 Jazzy build/test image for rasptank_ros2.
# For day-to-day work on the PC, install ROS 2 Jazzy natively (see README);
# this image is for clean builds, tests and CI.
FROM ros:jazzy-ros-base

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros2-control \
      ros-jazzy-ros2-controllers \
      ros-jazzy-imu-processors \
      ros-jazzy-imu-filter-madgwick \
      ros-jazzy-robot-localization \
      ros-jazzy-xacro \
      ros-jazzy-robot-state-publisher \
      ros-jazzy-ament-cmake-gtest \
      python3-colcon-common-extensions \
      liblgpio-dev \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
