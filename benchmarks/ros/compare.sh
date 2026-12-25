#!/usr/bin/env bash
# Preserve both reports and run the control even if the strict baseline fails.
set -euo pipefail
cd "$(dirname "$0")"
out=$(mktemp -d "${TMPDIR:-/tmp}/catbot-ros.XXXXXXXX")
echo "ROS comparison reports in $out"
status=0
for depth in 1 10; do
  BENCH_RESULTS="$out/depth-$depth" ./local.sh "$@" --receive-depth "$depth" || status=1
done
exit "$status"
