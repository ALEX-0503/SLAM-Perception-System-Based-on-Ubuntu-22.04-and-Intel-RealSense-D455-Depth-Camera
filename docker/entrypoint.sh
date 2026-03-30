#!/usr/bin/env bash
set -eo pipefail
set +u
# shellcheck source=/dev/null
source /opt/ros/humble/setup.bash
set -u
exec "$@"
