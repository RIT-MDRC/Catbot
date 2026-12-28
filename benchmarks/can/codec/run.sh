#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../../.."
dbc=src/foundation/foundation/component/motor/odrive-cansimple.dbc
probe=benchmarks/can/codec
if [[ ${CATBOT_TEST_VCAN:-0} != 1 ]]; then
    cargo build --locked --manifest-path "$probe/Cargo.toml"
fi
.venv/bin/python "$probe/vectors.py" "$dbc" | "$probe/target/debug/odrive-codec-probe" "$dbc"
