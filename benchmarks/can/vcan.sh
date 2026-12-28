#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
[[ $(uname -s) == Linux && $(id -u) != 0 ]] || { echo "Run as a normal Linux user with sudo access"; exit 1; }
namespace=catbot-test-$$
cargo build --locked --manifest-path benchmarks/can/codec/Cargo.toml
sudo modprobe vcan
sudo ip netns add "$namespace"
trap 'sudo ip netns del "$namespace"' EXIT
sudo ip -n "$namespace" link add cbtest0 type vcan
sudo ip -n "$namespace" link set cbtest0 up
sudo ip netns exec "$namespace" runuser -u "$(id -un)" -- env \
    "PATH=$PATH" CATBOT_TEST_VCAN=1 "CAN_SEED=${CAN_SEED:-25}" \
    "CAN_FAULTS=${CAN_FAULTS:-100}" "CAN_CYCLES=${CAN_CYCLES:-3}" \
    "CAN_SECONDS=${CAN_SECONDS:-0}" "$PWD/benchmarks/can/run.sh" "$@"
