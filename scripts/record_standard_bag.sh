#!/usr/bin/env bash
# Record a standard rosbag for offline ROI / RTAB integration work.
set -eo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
set +u
# shellcheck source=/dev/null
source /opt/ros/humble/setup.bash
set -u

TOPIC_FILE="${TOPIC_FILE:-${WS_ROOT}/config/standard_bag_topics.txt}"
OUT_DIR="${1:-${WS_ROOT}/bags/slam_standard_$(date +%Y%m%d_%H%M%S)}"

if [ ! -f "${TOPIC_FILE}" ]; then
  echo "Topic list not found: ${TOPIC_FILE}" >&2
  exit 1
fi

mapfile -t TOPICS < <(grep -v '^[[:space:]]*#' "${TOPIC_FILE}" | grep -v '^[[:space:]]*$' | sed 's/[[:space:]]*#.*//' | sed 's/[[:space:]]*$//')

if [ "${#TOPICS[@]}" -eq 0 ]; then
  echo "No topics in ${TOPIC_FILE}" >&2
  exit 1
fi

mkdir -p "$(dirname "${OUT_DIR}")"
echo "Recording to: ${OUT_DIR}"
echo "Topics (${#TOPICS[@]}):"
printf '  %s\n' "${TOPICS[@]}"
exec ros2 bag record "${TOPICS[@]}" -o "${OUT_DIR}"
