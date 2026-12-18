#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
colcon build --base-paths src --cmake-args -DBUILD_TESTING=OFF
