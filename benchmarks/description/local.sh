#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
out="$PWD/benchmarks/results/linux-arm64"
mkdir -p "$out"
echo '{"parity_pass":false,"error":"incomplete Docker run"}' > "$out/report.json"
mounts=()
for path in benchmarks/description rust external/catbot-common/rust external/catbot-common/src/catbot_description src/foundation/foundation; do
  mounts+=(-v "$PWD/$path:/pi/$path:ro")
done
if [[ -n ${PROFILE:-} ]]; then
  [[ -f $PROFILE ]] || { echo "Profile file required" >&2; exit 2; }
  mounts+=(-v "$(cd "$(dirname "$PROFILE")" && pwd)/$(basename "$PROFILE"):/profile.json:ro" -e PROFILE=/profile.json)
fi
exec docker run --rm --platform linux/arm64 -w /pi "${mounts[@]}" \
  -v "$out:/results" -e BENCH_RESULTS=/results -e CARGO_TARGET_DIR=/tmp/target \
  -e COMMON_REV="$(git -C external/catbot-common rev-parse HEAD)" \
  -e CATBOT_REV="$(git rev-parse HEAD)" -e ROUNDS -e ITERATIONS \
  -e RUSTUP_TOOLCHAIN=1.89.0 -e PYTHONDONTWRITEBYTECODE=1 \
  rust:1.89.0-bookworm bash benchmarks/description/run.sh
