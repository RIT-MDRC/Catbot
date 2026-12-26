#!/usr/bin/env bash
# Build and exercise a shadow binary without exposing the fixture to live DDS.
set -euo pipefail
cd "$(dirname "$0")/../.."
image=catbot-supervisor-shadow:local
docker build --platform linux/arm64 --build-arg COMMON_REV="$(git -C external/catbot-common rev-parse HEAD)" \
    -f benchmarks/ros/Dockerfile -t "$image" .
exec docker run --rm --platform linux/arm64 --network none \
    -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=87 -e CATBOT_SHADOW_AXES=flk \
    --entrypoint bash "$image" -ec '
        source install/setup.bash
        install/catbot_rust_probe/lib/catbot_rust_probe/supervisor_shadow &
        pid=$!
        trap "kill $pid || true" EXIT
        python3 shadow_smoke.py
        kill -0 "$pid"
    '
