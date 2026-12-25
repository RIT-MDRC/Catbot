#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
probe=benchmarks/ros
out="${BENCH_RESULTS:-$PWD/$probe/results/local}"
mkdir -p "$out"
echo '{"pass":false,"error":"local build or run incomplete"}' > "$out/report.json"
revision=$(git -C external/catbot-common rev-parse HEAD)
docker build --platform linux/arm64 --build-arg COMMON_REV="$revision" \
  -f "$probe/Dockerfile" -t catbot-ros-probe:local .
exec docker run --rm --platform linux/arm64 --network none \
  -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=87 \
  -v "$out:/work/benchmarks/ros/results" catbot-ros-probe:local "$@"
