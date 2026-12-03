#!/usr/bin/env bash
# Run from any directory. The package is placed alongside the dashboard.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
if [[ ! -x node_modules/.bin/foxglove-extension ]]; then
  echo 'Dependencies are missing; run npm ci in this directory first.' >&2
  exit 1
fi
npm run test:manual
npm run package
built_name="ritmdrc.catbot-tuning-$(node -p 'require("./package.json").version').foxe"
[[ -f "$built_name" ]] || { echo "Package not found: $built_name" >&2; exit 1; }
# Ship under a stable name: the version lives inside the .foxe (its
# package.json), and a versioned filename changes the package's file set
# on every bump, which breaks incremental colcon builds against a stale
# build/ staging area. Remove any legacy versioned packages so exactly
# one .foxe is ever present for setup.py's glob to pick up.
package_name="ritmdrc.catbot-tuning.foxe"
mv -f "$built_name" "../$package_name"
rm -f ../ritmdrc.catbot-tuning-*.foxe
printf '\nExtension package: %s/../%s\n' "$PWD" "$package_name"
