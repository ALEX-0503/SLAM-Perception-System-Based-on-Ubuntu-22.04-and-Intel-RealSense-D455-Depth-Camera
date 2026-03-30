#!/usr/bin/env bash
# Launch D455 with settings aligned to the SLAM plan: aligned RGB-D, moderate resolution, stable for recording.
set -eo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
set +u
# shellcheck source=/dev/null
source /opt/ros/humble/setup.bash
set -u

# Depth/color profile: 848x480 @ 15 Hz (plan: 848x480 or 640x480 @ 15–30 fps).
# Override on the command line, e.g.:
#   DEPTH_PROFILE=640,480,30 RGB_PROFILE=640,480,30 ./start_d455_for_slam.sh
DEPTH_PROFILE="${DEPTH_PROFILE:-848,480,15}"
RGB_PROFILE="${RGB_PROFILE:-848,480,15}"

exec ros2 launch realsense2_camera rs_launch.py \
  device_type:=d455 \
  camera_namespace:=camera \
  camera_name:=camera \
  align_depth.enable:=true \
  enable_sync:=true \
  depth_module.depth_profile:="${DEPTH_PROFILE}" \
  rgb_camera.color_profile:="${RGB_PROFILE}" \
  pointcloud.enable:=false \
  publish_tf:=true \
  "$@"
