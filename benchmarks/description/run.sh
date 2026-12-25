#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
root=$PWD
iterations=${ITERATIONS:-500}
rounds=${ROUNDS:-5}
for n in "$iterations" "$rounds"; do
  [[ "$n" =~ ^[1-9][0-9]*$ ]] || { echo "positive integers required" >&2; exit 2; }
done
out=${BENCH_RESULTS:-"$root/benchmarks/results/description"}
mkdir -p "$out"
echo '{"parity_pass":false,"error":"incomplete run"}' > "$out/report.json"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
export PYTHONPATH="$root/src/foundation:$root/external/catbot-common/src/catbot_description:$root/external/catbot-common/src/catbot_description/test"
if [[ -n ${PROFILE:-} ]]; then
  cp "$PROFILE" "$tmp/input.json"
else
  python3 - <<'PY' > "$tmp/input.json"
import json
from mapping_fixture import profile_values
profile = profile_values()
profile["foundation"] = {"can_bus": {"fixture_bus": {}}}
print(json.dumps(profile))
PY
fi
export CARGO_TARGET_DIR=${CARGO_TARGET_DIR:-"$root/rust/target"}
(cd rust && cargo build --locked --release --example description_bench)
rust_version=$(cd rust && rustc --version)
rust_worker="$CARGO_TARGET_DIR/release/examples/description_bench"
worker=benchmarks/description
for ((i=0; i<rounds; i++)); do
  if ((i % 2 == 0)); then
    order=(python rust)
  else
    order=(rust python)
  fi
  for language in "${order[@]}"; do
    if [[ $language == python ]]; then
      python3 "$worker/worker.py" "$tmp/input.json" "$iterations" > "$tmp/$i.python"
    else
      "$rust_worker" "$tmp/input.json" "$iterations" > "$tmp/$i.rust"
    fi
  done
done
python3 "$worker/report.py" "$tmp" "$iterations" "$rounds" "$rust_version" \
  "${CATBOT_REV:-$(git rev-parse HEAD)}" "${COMMON_REV:-$(git -C external/catbot-common rev-parse HEAD)}" > "$tmp/report.json"
cp "$tmp/report.json" "$out/report.json"
echo "Parity passed. Report saved to $out/report.json"
