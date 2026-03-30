#!/usr/bin/env bash
# Quick helper: list topics before recording (verify names match config/standard_bag_topics.txt).
set -eo pipefail
set +u
# shellcheck source=/dev/null
source /opt/ros/humble/setup.bash
set -u
exec ros2 topic list
