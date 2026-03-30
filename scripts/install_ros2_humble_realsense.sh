#!/usr/bin/env bash
# Idempotent host setup: Ubuntu 22.04 + ROS 2 Humble + RealSense (D455) stack.
set -eo pipefail

if ! grep -q 'VERSION_ID="22.04"' /etc/os-release 2>/dev/null; then
  echo "Warning: This script targets Ubuntu 22.04 (Jammy)." >&2
fi

export DEBIAN_FRONTEND=noninteractive
sudo apt-get update -y
sudo apt-get install -y \
  software-properties-common \
  curl \
  gnupg \
  lsb-release

if [ ! -f /etc/apt/sources.list.d/ros2-latest.list ]; then
  sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" \
    | sudo tee /etc/apt/sources.list.d/ros2-latest.list > /dev/null
  sudo apt-get update -y
fi

sudo apt-get install -y \
  ros-humble-desktop \
  ros-humble-realsense2-camera \
  ros-humble-realsense2-description \
  ros-humble-rtabmap-odom \
  ros-humble-rtabmap-slam \
  ros-humble-rtabmap-viz \
  python3-argcomplete \
  python3-colcon-common-extensions

if ! dpkg -l | grep -q librealsense2-udev-rules; then
  echo "Installing Intel RealSense SDK packages (librealsense2) from Intel repo if needed..."
  sudo mkdir -p /etc/apt/keyrings
  if [ ! -f /etc/apt/keyrings/librealsense.gpg ]; then
    curl -sSf https://librealsense.intel.com/Debian/librealsense.pgp \
      | sudo tee /etc/apt/keyrings/librealsense.gpg > /dev/null
  fi
  echo "deb [signed-by=/etc/apt/keyrings/librealsense.gpg] https://librealsense.intel.com/Debian/apt-repo $(lsb_release -cs) main" \
    | sudo tee /etc/apt/sources.list.d/librealsense.list > /dev/null
  sudo apt-get update -y
  sudo apt-get install -y librealsense2-dkms librealsense2-utils librealsense2-dev || true
fi

echo "Done. Source the workspace: source /opt/ros/humble/setup.bash"
