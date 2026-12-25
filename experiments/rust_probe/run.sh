#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
mkdir -p results deps
echo '{"pass":false,"error":"build or runner incomplete"}' > results/report.json
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${PROBE_DOMAIN:-87}"
# Use Cargo.lock's rosidl_runtime_rs. A source overlay overrides the locked crate.
if [[ ! -d deps/rosidl_rust ]]; then
  git clone --depth 1 https://github.com/ros2-rust/rosidl_rust.git deps/rosidl_rust
fi
for project in rcl_interfaces rosidl_defaults unique_identifier_msgs; do
  if [[ ! -d deps/$project ]]; then
    git clone --depth 1 -b humble "https://github.com/ros2/$project.git" "deps/$project"
  fi
done
{
  uname -a
  rustc --version
  python3 --version
  echo "catbot-common ${COMMON_REV:-$(git -C ../../external/catbot-common rev-parse HEAD)}"
  for dir in deps/{rosidl_rust,rcl_interfaces,rosidl_defaults,unique_identifier_msgs}; do
    echo "$dir $(git -C "$dir" rev-parse HEAD)"
  done
  sha256sum *.py run.sh probe/Cargo* probe/src/main.rs
} > results/environment.txt
colcon build --base-paths deps/{rosidl_rust,rcl_interfaces,rosidl_defaults,unique_identifier_msgs} \
  ../../src/catbot_interfaces --packages-skip test_msgs --parallel-workers 2 \
  --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
colcon build --base-paths probe --cargo-args " --release" " --locked"
source install/setup.bash
if [[ ${1:-} == --build-only ]]; then exit 0; fi
exec python3 run.py "$@"
