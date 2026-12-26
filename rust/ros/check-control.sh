#!/usr/bin/env bash
# rclrs uses watch channels for parameters. Never enable its Tokio runtime.
set -euo pipefail
cd "$(dirname "$0")"
features=$(cargo tree --locked -e features -i tokio)
if grep -Eq 'tokio feature "(rt|rt-multi-thread)"' <<< "$features"; then
    echo "Tokio runtime enabled in ROS overlay" >&2
    exit 1
fi
