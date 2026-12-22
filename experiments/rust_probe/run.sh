#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
mkdir -p results deps
echo '{"pass":false,"error":"build or runner incomplete"}' > results/report.json
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${PROBE_DOMAIN:-87}"
for project in rosidl_rust rosidl_runtime_rs; do
  if [[ ! -d deps/$project ]]; then
    git clone --depth 1 "https://github.com/ros2-rust/$project.git" "deps/$project"
  fi
done
for project in rcl_interfaces rosidl_defaults unique_identifier_msgs; do
  if [[ ! -d deps/$project ]]; then
    git clone --depth 1 -b humble "https://github.com/ros2/$project.git" "deps/$project"
  fi
done
{
  uname -a
  rustc --version
  python3 --version
  for dir in deps/* ../../external/catbot-common; do
    echo "$dir $(git -C "$dir" rev-parse HEAD)"
  done
  sha256sum *.py run.sh probe/Cargo* probe/src/main.rs
} > results/environment.txt
colcon build --base-paths deps ../../src/catbot_interfaces --parallel-workers 2 \
  --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
colcon build --base-paths probe --cargo-args " --release" " --locked"
source install/setup.bash
exec python3 run.py "$@"
