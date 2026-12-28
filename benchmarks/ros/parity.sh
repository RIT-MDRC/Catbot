#!/usr/bin/env bash
# The real two supervisors, synthetic devices, no external DDS access.
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p benchmarks/ros/results
if [[ ${1:-} != --no-build ]]; then
    ./benchmarks/ros/shadow.sh
    docker build --platform linux/arm64 -f rust/ros/Dockerfile -t catbot-supervisor-rs:local .
fi
case ${PARITY_AXES:-1} in
    1) names=flk ;;
    12) names=flk,frk,blk,brk,flf,frf,blf,brf,fla,fra,bla,bra ;;
    *) echo "PARITY_AXES must be 1 or 12" >&2; exit 2 ;;
esac
out=$(mktemp -d "$PWD/benchmarks/ros/results/parity.XXXXXXXX")
echo "Supervisor comparison report in $out"
# Stage fake telemetry in Docker storage. Some runners forbid writes under
# /sys even with a tmpfs mount, so publish the completed fixture read-only.
fixture=$(docker volume create)
trap 'docker volume rm "$fixture" >/dev/null' EXIT
docker run --rm --platform linux/arm64 --network none \
    -v "$PWD/benchmarks/ros/fixture/class:/source:ro" -v "$fixture:/fixture" \
    --entrypoint cp catbot-supervisor-rs:local -r /source/. /fixture/
docker run --rm --platform linux/arm64 --network none \
    -e FIXTURE_NAMES="$names" -e PARITY_SAMPLES="${PARITY_SAMPLES:-100}" -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=88 \
    -v "$out:/results" -v "$PWD:/repo:ro" -v "$fixture:/sys/class:ro" \
    --entrypoint bash catbot-supervisor-rs:local -ec '
        source install/setup.bash
        export PYTHONPATH=/repo/src/catbot_supervisor:/repo/src/catbot_supervisor_pi:/repo/src/catbot_description:$PYTHONPATH
        args=(--ros-args -p "actuator_names:=[$FIXTURE_NAMES]" -p "health_period_seconds:=0.1")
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
