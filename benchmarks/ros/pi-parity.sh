#!/usr/bin/env bash
# Use only on a spare host. All devices are synthetic, including Foundation.
set -euo pipefail
cd "$(dirname "$0")"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=82
export PARITY_SAMPLES="${PARITY_SAMPLES:-3000}"
export PYTHONPATH="$PWD:$PWD/integration:$PWD/../../src/catbot_supervisor:$PWD/../../src/catbot_supervisor_pi:$PWD/../../src/catbot_description:${PYTHONPATH:-}"
python=${PYTHON:-python3}
binary=${SUPERVISOR_BINARY:-install/catbot_supervisor_rs/lib/catbot_supervisor_rs/catbot_supervisor_rs}
test -x "$binary"
mkdir -p results
out=$(mktemp -d "$PWD/results/parity.XXXXXXXX")
export PARITY_OUTPUT="$out/parity.json"
export PARITY_NAMESPACE="/bench_${out##*.}"
echo "$PARITY_OUTPUT"
topics=$("$python" -c 'from test_supervisor_parity import ENDPOINTS; print(*ENDPOINTS, sep="\n")')
test -n "$topics"
pids=()
cleanup() {
    for pid in "${pids[@]}"; do kill "$pid" 2>/dev/null || true; done
    wait || true
}
trap cleanup EXIT
export BENCH_BACKEND="${BENCH_BACKEND:-paired}"
case "$BENCH_BACKEND" in
    paired) backends=(python rust) ;;
    python|rust) backends=("$BENCH_BACKEND") ;;
    *) exit 2 ;;
esac
for backend in "${backends[@]}"; do
    prefix=$PARITY_NAMESPACE
    command=("$python" -c 'from catbot_supervisor_pi.node import main; main()')
    if [[ $backend == rust ]]; then
        if [[ $BENCH_BACKEND == paired ]]; then prefix+=/shadow; fi
        command=("$binary")
    fi
    args=(--ros-args -r "__ns:=$prefix" -p 'actuator_names:=[flk]' -p "network_interface:=${BENCH_INTERFACE:-eth0}")
    while read -r topic; do
        [[ $topic == /* ]]
        args+=(-r "$topic:=$prefix$topic")
    done <<< "$topics"
    "${command[@]}" "${args[@]}" &
    pids+=("$!")
done
if [[ $BENCH_BACKEND != paired ]]; then
    "$python" integration/test_timing.py
else
"$python" - <<'PY'
import os
from pathlib import Path
from test_supervisor_parity import Node, exercise, rclpy
root = os.environ["PARITY_NAMESPACE"]
rclpy.init()
node = Node("phase_two_peer", namespace=root)
try:
    exercise(node, root, Path(os.environ["PARITY_OUTPUT"]))
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
fi
for pid in "${pids[@]}"; do kill -0 "$pid"; done
