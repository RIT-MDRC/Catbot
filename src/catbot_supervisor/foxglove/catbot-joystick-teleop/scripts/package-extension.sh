#!/usr/bin/env bash
# Run from any directory. The package is placed alongside the dashboard,
# next to the catbot-tuning package.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
if [[ ! -x node_modules/.bin/foxglove-extension ]]; then
  echo 'Dependencies are missing; run npm ci in this directory first.' >&2
  exit 1
fi
npm run test:manual
npm run package
package_name="ritmdrc.catbot-joystick-teleop-$(node -p 'require("./package.json").version').foxe"
[[ -f "$package_name" ]] || { echo "Package not found: $package_name" >&2; exit 1; }
mv -f "$package_name" "../$package_name"
printf '\nExtension package: %s/../%s\n' "$PWD" "$package_name"
