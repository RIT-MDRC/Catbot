#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
if [[ ${CATBOT_TEST_VCAN:-0} == 1 ]]; then
    ./benchmarks/can/codec/run.sh
fi
export PYTHONPATH="$PWD/src/foundation/foundation:${PYTHONPATH:-}"
mkdir -p benchmarks/results
out=$(mktemp -d "$PWD/benchmarks/results/can.XXXXXXXX")
echo "CAN report: $out"
rustc --edition=2024 --crate-type=lib --crate-name=pi_supervisor rust/supervisor/src/lib.rs -o "$out/libpi_supervisor.rlib"
rustc --edition=2024 benchmarks/can/gate.rs --extern pi_supervisor="$out/libpi_supervisor.rlib" -o "$out/gate"
"$out/gate" < benchmarks/can/events.txt > "$out/rust-gate.txt"
export CAN_BENCH_DIR="$out"
code=0
.venv/bin/python -m pytest -q benchmarks/can --junitxml="$out/tests.xml" "$@" || code=$?
.venv/bin/python benchmarks/can/report.py "$code" "$@"
exit "$code"
