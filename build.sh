#!/usr/bin/env bash
# Pi workspace build entry point.
#
# Thin profile wrapper: the build logic lives in catbot-common's
# tools/build-core.sh (sourced from the pinned submodule); this
# file sets only the Pi profile and the running-process guard.
# The actual colcon invocation stays governed by
# colcon_defaults.yaml.

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
workspace=$script_dir

BUILD_WORKSPACE=$workspace
# Package inventory is declared once in workspace-manifest.json;
# BUILD_CORE_PACKAGES is populated from it below, after --help.
BUILD_ROOT_FAIL_MSG='Run as the normal Pi workspace user, not root: root-owned build/install trees cannot be written by the robot account.'
BUILD_VENV_FAIL_MSG="A Python venv is active (${VIRTUAL_ENV:-}). Deactivate it: ROS Humble must build with the system Python, not a project venv."
# The Pi's apt setuptools 59.6.0 was verified on 2026-12-03 and
# needs no pin; the failure mode is a newer setuptools shadowing
# it from ~/.local.
BUILD_SETUPTOOLS_FAIL_MSG='The system Python setuptools lacks the legacy develop --uninstall/--editable options (setuptools 80+). The Pi normally uses apt setuptools 59.6.0 with no pin; check for a setuptools 80+ shadowing it in ~/.local with: /usr/bin/python3 -c "import setuptools; print(setuptools.__version__, setuptools.__file__)"'
BUILD_USAGE='Usage: ./build.sh [options]

Build the Catbot Pi workspace in this checkout. The build is safe to re-run:
colcon skips unchanged packages, stale per-package build/install trees are
cleaned when they would poison the next build, and the build stamp is written
only after a verified successful full build.

Options:
  --pull [REF]        Fetch first, optionally switch to branch REF, then
                      fast-forward pull before building. Without --pull the
                      build does not touch the network or the working tree.
  --packages "A B"    Build only these packages (colcon --packages-select).
  --jobs N            Parallel build workers (default 4).
  --full-clean        Delete build/ and install/ before building.
  --allow-running     Build while Foundation or the Pi supervisor is running.
                      Dangerous: the rebuild rewrites the install tree under
                      the live nodes.
  --min-free-gb N     Require this much free disk before building (default 5).
  -h, --help          Show this help.

Guards and repairs, in order: single-instance lock; refuse an active Python
venv; refuse root; ROS Humble, colcon, and setuptools preflight; refuse while
live Pi ROS processes are running; disk-space preflight; optional
fast-forward-only source update; targeted per-package cleans for dangling
install symlinks, CMake caches pointing at another source path, and files
deleted since the last successful full build; pruning of prefix-path
entries the cleans left dangling, so colcon does not warn about them;
post-build verification that the core packages resolve from this
workspace'\''s install tree with no dangling
symlinks.

Build mode comes from colcon_defaults.yaml (symlink-install, 4 workers,
console_cohesion+). This script does not pass build-mode flags that would
override those defaults. Shared build logic: external/catbot-common/tools/build-core.sh.'

for arg in "$@"; do
    case $arg in
        -h|--help) printf '%s\n' "$BUILD_USAGE"; exit 0 ;;
    esac
done

manifest=$workspace/workspace-manifest.json
if ! manifest_packages=$(python3 -c 'import json, sys; manifest = json.load(open(sys.argv[1])); print("\n".join(package["name"] for package in manifest["pi_packages"] + manifest["common_packages"]))' "$manifest"); then
    printf 'Error: could not read Pi package inventory from %s\n' "$manifest" >&2
    exit 1
fi
mapfile -t BUILD_CORE_PACKAGES <<<"$manifest_packages"
if (( ${#BUILD_CORE_PACKAGES[@]} == 0 )); then
    printf 'Error: no Pi packages declared in %s\n' "$manifest" >&2
    exit 1
fi

running_pi_processes() {
    # rpi.launch.py starts exactly these two executables:
    #   foundation/main and catbot_supervisor_pi/rpi
    # Also catch the ros2 launch parent itself.
    pgrep -af '(^|/)install/foundation/lib/foundation/main([[:space:]]|$)|(^|/)install/catbot_supervisor_pi/lib/catbot_supervisor_pi/rpi([[:space:]]|$)|ros2[[:space:]]+launch[[:space:]]+catbot_supervisor_pi[[:space:]]+rpi\.launch\.py([[:space:]]|$)' || true
}

build_running_guard() {
    local running
    running=$(running_pi_processes)
    [[ -n $running ]] || return 0

    if (( ! allow_running )); then
        printf 'Error: Pi ROS processes are running and a rebuild rewrites the install tree under the live nodes. Stop the robot processes first, or pass --allow-running.\n%s\n' "$running" >&2
        exit 1
    fi

    note 'WARNING: building while Pi ROS processes are running (--allow-running).'
    printf '%s\n' "$running"
}

# Fresh-clone bootstrap: check out the pinned catbot-common first
# if the core is not present yet. No-op when it already is, so
# guard order on an initialized checkout is unchanged.
core=$workspace/external/catbot-common/tools/build-core.sh
if [[ ! -r $core ]]; then
    git -C "$workspace" submodule update --init external/catbot-common ||
        { printf 'Error: could not check out external/catbot-common at its pinned commit. Check network access, then run: git submodule update --init external/catbot-common\n' >&2; exit 1; }
fi
# shellcheck disable=SC1090
source "$core"

if [[ ${BASH_SOURCE[0]} == "$0" ]]; then
    build_main "$@"
fi
