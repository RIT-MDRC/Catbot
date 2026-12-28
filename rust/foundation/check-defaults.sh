#!/usr/bin/env bash
# Use a disposable package tree so failing a build cannot alter the live configuration.
set -euo pipefail
cd "$(dirname "$0")/../.."
temp=$(mktemp -d)
trap 'rm -rf "$temp"' EXIT
mkdir -p "$temp"/{rust,src/foundation/foundation,external}
ln -s "$PWD/external/catbot-common" "$temp/external/catbot-common"
cp -R rust/{Cargo.toml,Cargo.lock,contract,foundation,foundation-config,supervisor} "$temp/rust/"
base=src/foundation/foundation
cp "$base"/{hardware_protocol.json,pinconfig.json} "$temp/$base/"
ln -s "$PWD/$base/component" "$temp/$base/component"
cd "$temp/rust"
cargo build --locked -p pi_foundation
hardware=../src/foundation/foundation/pinconfig.json
protocol=../src/foundation/foundation/hardware_protocol.json
target/debug/pi_foundation "$hardware" "$protocol"
python3 - "$hardware" <<'PY'
import json, pathlib, sys
path = pathlib.Path(sys.argv[1])
data = json.loads(path.read_text())
one, two, *_ = data["odrive_motor"].values()
two["axis_id"] = one["axis_id"]
path.write_text(json.dumps(data))
PY
if target/debug/pi_foundation "$hardware" "$protocol" 2>startup.log; then
    echo "Startup accepted duplicate axis" >&2
    exit 1
fi
if cargo build --locked -p pi_foundation 2>build.log; then
    echo "Build accepted duplicate axis" >&2
    exit 1
fi
grep -F '.axis_id' startup.log
grep -F '.axis_id' build.log
