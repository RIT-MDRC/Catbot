#!/usr/bin/env bash
# The real two supervisors, synthetic devices, no external DDS access.
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p benchmarks/ros/results
if [[ ${1:-} != --no-build ]]; then
    ./benchmarks/ros/shadow.sh
    docker build --platform linux/arm64 -f rust/ros/Dockerfile -t catbot-supervisor-rs:local .
fi
out=$(mktemp -d "$PWD/benchmarks/ros/results/parity.XXXXXXXX")
echo "Supervisor comparison report in $out"
exec docker run --rm --platform linux/arm64 --network none \
    -e PARITY_SAMPLES="${PARITY_SAMPLES:-100}" -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=88 \
    -v "$out:/results" -v "$PWD:/repo:ro" -v "$PWD/benchmarks/ros/fixture/class:/sys/class:ro" \
    --entrypoint bash catbot-supervisor-rs:local -ec '
        source install/setup.bash
        export PYTHONPATH=/repo/src/catbot_supervisor:/repo/src/catbot_supervisor_pi:/repo/src/catbot_description:$PYTHONPATH
        args=(--ros-args -p "actuator_names:=[flk]" -p "health_period_seconds:=0.1")
        python3 -c "from catbot_supervisor_pi.node import main; main()" "${args[@]}" &
        py=$!
        trap "kill $py || true" EXIT
        topics=$(python3 /repo/benchmarks/ros/integration/test_supervisor_parity.py --topics)
        test -n "$topics"
        while read -r topic; do
            args+=(-r "$topic:=/shadow$topic")
        done <<< "$topics"
        install/catbot_supervisor_rs/lib/catbot_supervisor_rs/catbot_supervisor_rs "${args[@]}" -r __ns:=/shadow &
        rs=$!
        trap "kill $py $rs || true" EXIT
        python3 /repo/benchmarks/ros/integration/test_supervisor_parity.py
        kill -0 "$py" "$rs"
    '
