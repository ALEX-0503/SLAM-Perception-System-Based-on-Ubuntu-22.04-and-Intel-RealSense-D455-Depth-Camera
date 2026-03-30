#!/usr/bin/env bash
# Offline development: play a rosbag in a loop at real-time rate (adjust with RATE_FACTOR).
# Optional: CLOCK_HZ=100 to publish /clock for use_sim_time workflows.
set -eo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
set +u
# shellcheck source=/dev/null
source /opt/ros/humble/setup.bash
set -u

BAG_PATH="${1:?Usage: $0 <bag_directory_or_mcap_file> [extra ros2 bag play args]}"
shift || true

RATE_FACTOR="${RATE_FACTOR:-1.0}"
LOOP="${LOOP:-1}"

ARGS=(-r "${RATE_FACTOR}")
if [ "${LOOP}" = "1" ]; then
  ARGS+=(-l)
fi
if [ -n "${CLOCK_HZ:-}" ]; then
  ARGS+=(--clock "${CLOCK_HZ}")
fi

# Bag path: recorded directory (metadata.yaml + .db3) or a single .mcap file.
exec ros2 bag play "${BAG_PATH}" "${ARGS[@]}" "$@"
