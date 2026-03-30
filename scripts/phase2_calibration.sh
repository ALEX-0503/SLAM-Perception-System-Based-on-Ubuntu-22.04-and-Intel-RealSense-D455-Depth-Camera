#!/usr/bin/env bash
# Source ROS + workspace and launch phase 2 (TF + ROI log + timestamp verifier).
set -eo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "${SCRIPT_DIR}/.." && pwd)"
set +u
# shellcheck source=/dev/null
source /opt/ros/humble/setup.bash
# shellcheck source=/dev/null
source "${WS}/ros2_ws/install/setup.bash"
set -u

CFG="${1:-${WS}/ros2_ws/src/perception_calib/config/phase2_calibration.yaml}"
exec ros2 launch perception_calib phase2_calibration.launch.py "config_file:=${CFG}"
