#!/usr/bin/env bash
set -eo pipefail
export LC_NUMERIC=en_US.UTF-8
export LC_ALL=en_US.UTF-8
source /opt/ros/humble/setup.bash
if [ -f /home/arda/source/2209/install/setup.bash ]; then
  source /home/arda/source/2209/install/setup.bash
fi
exec "$@"

