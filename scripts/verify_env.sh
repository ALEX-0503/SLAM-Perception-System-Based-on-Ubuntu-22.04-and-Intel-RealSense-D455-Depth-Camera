#!/usr/bin/env bash
# Sanity-check ROS 2 Humble + RealSense packages (run on host or in container).
set -eo pipefail
set +u
# shellcheck source=/dev/null
source /opt/ros/humble/setup.bash
set -u

echo "== ROS 2 =="
echo "ROS_DISTRO=${ROS_DISTRO:-}"
command -v ros2

echo "== Core packages =="
dpkg -l | grep -E 'ros-humble-realsense2-camera|ros-humble-desktop' || true

echo "== RTAB-Map (required for rtabmap_stack launch) =="
if dpkg -l | grep -q 'ros-humble-rtabmap-odom'; then
  dpkg -l | grep -E 'ros-humble-rtabmap-(odom|slam|viz)' || true
else
  echo "MISSING: install with: sudo apt install ros-humble-rtabmap-odom ros-humble-rtabmap-slam ros-humble-rtabmap-viz"
fi

echo "== librealsense (optional CLI) =="
if command -v rs-enumerate-devices >/dev/null 2>&1; then
  rs-enumerate-devices -s || true
else
  echo "rs-enumerate-devices not found (install librealsense2-utils)."
fi

echo "== OK =="
