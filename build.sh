#!/usr/bin/env bash
# Pi workspace build entry point.
#
# This script intentionally keeps the actual colcon invocation governed by
# colcon_defaults.yaml. It adds the operational guards and stale-tree repairs
# that are easy to forget during a manual update on the robot.

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
workspace=$script_dir
ros_setup=/opt/ros/humble/setup.bash
stamp_rel=install/.catbot-build-stamp

pull=0
pull_ref=''
packages=''
jobs=4
full_clean=0
allow_running=0
min_free_gb=5
head_sha=''

core_packages=(
    foundation
    catbot_supervisor_pi
    catbot_supervisor
    catbot_interfaces
    catbot_description
)

declare -A pkg_src=()
declare -A pkg_name_by_dir=()
declare -A cleaned_packages=()

usage() {
    cat <<'EOF'
Usage: ./build.sh [options]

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
workspace's install tree with no dangling
symlinks.

Build mode comes from colcon_defaults.yaml (symlink-install, 4 workers,
console_cohesion+). This script does not pass build-mode flags that would
override those defaults.
EOF
}

fail() {
    printf 'Error: %s\n' "$*" >&2
    exit 1
}

note() {
    printf '==> %s\n' "$*"
}

is_positive_integer() {
    [[ $1 =~ ^[1-9][0-9]*$ ]]
}

parse_args() {
    while (( $# )); do
        case "$1" in
            --pull)
                pull=1
                if (( $# >= 2 )) && [[ $2 != --* ]]; then
                    pull_ref=$2
                    shift 2
                else
                    shift
                fi
                ;;
            --packages)
                (( $# >= 2 )) || fail '--packages requires a value'
                packages=$2
                shift 2
                ;;
            --jobs)
                (( $# >= 2 )) || fail '--jobs requires a value'
                jobs=$2
                shift 2
                ;;
            --full-clean)
                full_clean=1
                shift
                ;;
            --allow-running)
                allow_running=1
                shift
                ;;
            --min-free-gb)
                (( $# >= 2 )) || fail '--min-free-gb requires a value'
                min_free_gb=$2
                shift 2
                ;;
            -h|--help)
                usage
                exit 0
                ;;
            *)
                fail "Unknown option: $1"
                ;;
        esac
    done

    is_positive_integer "$jobs" || fail "--jobs must be a positive integer, got: $jobs"
    is_positive_integer "$min_free_gb" || fail "--min-free-gb must be a positive integer, got: $min_free_gb"
}

check_environment() {
    [[ -z ${VIRTUAL_ENV:-} ]] || fail "A Python venv is active ($VIRTUAL_ENV). Deactivate it: ROS Humble must build with the system Python, not a project venv."
    (( EUID != 0 )) || fail 'Run as the normal Pi workspace user, not root: root-owned build/install trees cannot be written by the robot account.'
    [[ -r $ros_setup ]] || fail "ROS Humble is not installed ($ros_setup missing)."
    command -v colcon >/dev/null || fail 'colcon is missing (python3-colcon-common-extensions).'
    command -v flock >/dev/null || fail 'flock is missing (util-linux).'
    command -v pgrep >/dev/null || fail 'pgrep is missing (procps).'

    # Symlink installs run setup.py develop for ament_python packages, and
    # colcon undoes a previous develop install on rebuilds. setuptools 80+
    # removed the legacy develop options that path needs. The Pi's apt
    # setuptools 59.6.0 was verified on 2026-12-03 and needs no pin; the
    # failure mode to watch for is a newer setuptools shadowing it from
    # ~/.local.
    /usr/bin/python3 - <<'PYEOF' || fail 'The system Python setuptools lacks the legacy develop --uninstall/--editable options (setuptools 80+). The Pi normally uses apt setuptools 59.6.0 with no pin; check for a setuptools 80+ shadowing it in ~/.local with: /usr/bin/python3 -c "import setuptools; print(setuptools.__version__, setuptools.__file__)"'
from setuptools.command.develop import develop

options = {name.rstrip("=") for name, _, _ in develop.user_options}
assert {"uninstall", "editable"} <= options
PYEOF
}

acquire_lock() {
    # Released automatically when this process exits for any reason.
    exec 9>"$workspace/.build.lock"
    flock -n 9 || fail 'Another build is already running in this workspace.'
}

running_pi_processes() {
    # rpi.launch.py starts exactly these two executables:
    #   foundation/main and catbot_supervisor_pi/rpi
    # Also catch the ros2 launch parent itself.
    pgrep -af '(^|/)install/foundation/lib/foundation/main([[:space:]]|$)|(^|/)install/catbot_supervisor_pi/lib/catbot_supervisor_pi/rpi([[:space:]]|$)|ros2[[:space:]]+launch[[:space:]]+catbot_supervisor_pi[[:space:]]+rpi\.launch\.py([[:space:]]|$)' || true
}

check_running_guard() {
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

check_disk_space() {
    local free_kb
    free_kb=$(df -Pk -- "$workspace" | awk 'NR==2 {print $4}')
    is_positive_integer "$free_kb" || fail "Could not determine free disk space for $workspace."
    (( free_kb >= min_free_gb * 1024 * 1024 )) || fail "Only $(( free_kb / 1024 / 1024 )) GiB free in $workspace; builds need at least ${min_free_gb} GiB. Check recordings and old build trees."
}

update_sources() {
    if (( pull )); then
        note 'Fetching and fast-forwarding sources...'
        git fetch --prune origin
        if [[ -n $pull_ref ]]; then
            if git show-ref --verify --quiet "refs/heads/$pull_ref"; then
                git checkout -- "$pull_ref"
            elif git show-ref --verify --quiet "refs/remotes/origin/$pull_ref"; then
                git checkout -B "$pull_ref" "origin/$pull_ref"
            else
                fail "--pull REF must name a local or origin branch, got: $pull_ref"
            fi
        fi
        git pull --ff-only
    fi

    # Shared packages are symlinks into the pinned catbot-common
    # submodule; make sure the pin is checked out before building.
    # No-op (and no network) when it already is.
    git submodule update --init external/catbot-common ||
        fail 'Could not check out external/catbot-common at its pinned commit.'

    head_sha=$(git rev-parse HEAD)
    note "Building $workspace at $head_sha"
}

load_package_map() {
    local manifest pkg_dir pkg_name
    pkg_src=()
    pkg_name_by_dir=()

    while IFS= read -r manifest; do
        pkg_dir=$(dirname -- "$manifest")
        pkg_name=$(sed -n 's:.*<name>[[:space:]]*\([^<]*\)[[:space:]]*</name>.*:\1:p' "$manifest" | head -n 1)
        [[ -n $pkg_name ]] || pkg_name=$(basename -- "$pkg_dir")
        pkg_src[$pkg_name]=$pkg_dir
        pkg_name_by_dir[$pkg_dir]=$pkg_name
    done < <(find src -name package.xml -not -path '*/.*' 2>/dev/null | sort)
}

clean_package() {
    local pkg=$1
    local reason=$2

    [[ -z ${cleaned_packages[$pkg]:-} ]] || return 0
    cleaned_packages[$pkg]=1

    if [[ -d build/$pkg || -d install/$pkg ]]; then
        note "Cleaning stale build/install for $pkg ($reason)"
        rm -rf -- "build/$pkg" "install/$pkg"
    fi
}

targeted_cleans() {
    local link rel owner cache pkg expected cached stamp last_sha deleted pkg_dir

    if (( full_clean )); then
        note 'Full clean: removing build/ and install/'
        rm -rf -- build install
        return 0
    fi

    # 1. Dangling symlinks in install/: a deleted source file can leave a
    #    dead symlink-install link behind. Clean only the owning package.
    if [[ -d install ]]; then
        while IFS= read -r -d '' link; do
            rel=${link#install/}
            owner=${rel%%/*}
            [[ -d install/$owner ]] || continue
            clean_package "$owner" 'dangling install symlink'
        done < <(find install -xtype l -print0 2>/dev/null)
    fi

    # 2. CMake cache pointing at a different source path: a moved checkout
    #    or a build through another base path poisons later builds.
    for cache in build/*/CMakeCache.txt; do
        [[ -f $cache ]] || continue
        pkg=$(basename -- "$(dirname -- "$cache")")
        expected=${pkg_src[$pkg]:-}
        [[ -n $expected ]] || continue
        cached=$(grep -m1 '^CMAKE_HOME_DIRECTORY:INTERNAL=' "$cache" | cut -d= -f2- || true)
        if [[ -n $cached && $cached != "$workspace/$expected" ]]; then
            clean_package "$pkg" "CMake cache source path is $cached"
        fi
    done

    # 3. Files deleted since the last successful full build, even if no
    #    symlink dangled. The stamp records that build's HEAD.
    stamp=$workspace/$stamp_rel
    if [[ -r $stamp ]]; then
        last_sha=$(awk -F= '$1=="head" {print $2}' "$stamp")
        if [[ -n $last_sha && $last_sha != "$head_sha" ]] && git cat-file -e "$last_sha^{commit}" 2>/dev/null; then
            while IFS= read -r deleted; do
                [[ $deleted == src/*/* ]] || continue
                rel=${deleted#src/}
                pkg_dir=src/${rel%%/*}
                pkg=${pkg_name_by_dir[$pkg_dir]:-$(basename -- "$pkg_dir")}
                clean_package "$pkg" 'files deleted since last build'
            done < <(git diff --name-only --diff-filter=D "$last_sha" "$head_sha" -- src 2>/dev/null)
        fi
    fi
}

# The cleans above delete install/<pkg> dirs, but a shell that had this
# workspace sourced still lists them in the prefix-path variables it
# handed us, and colcon warns once per missing entry at startup
# (colcon_ros.prefix_path: "The path ... doesn't exist"). Drop entries
# that no longer exist; existing entries keep their order, so selective
# builds can still resolve already-installed sibling packages.
prune_missing_prefix_paths() {
    local var entry joined
    local -a kept=()
    for var in AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH; do
        [[ -n ${!var:-} ]] || continue
        kept=()
        while IFS= read -r entry; do
            if [[ -n $entry && -d $entry ]]; then
                kept+=("$entry")
            fi
        done <<< "${!var//:/$'\n'}"
        joined=$(IFS=:; echo "${kept[*]:-}")
        if [[ -n $joined ]]; then
            export "$var=$joined"
        else
            unset "$var"
        fi
    done
}

build_workspace() {
    local log_dir build_log pyver started build_rc failed
    local -a colcon_args=(build)

    log_dir=$workspace/log/catbot-build
    mkdir -p -- "$log_dir"
    build_log=$log_dir/build-$(date +%Y%m%d-%H%M%S).log
    note "Building (log: $build_log)"

    # ROS setup.bash references unset variables, which is fatal under set -u.
    set +u
    # shellcheck disable=SC1091
    source "$ros_setup"
    set -u
    prune_missing_prefix_paths

    pyver=$(/usr/bin/python3 -c 'import sys; print("%d.%d" % sys.version_info[:2])')
    [[ $pyver == 3.10 ]] || note "WARNING: building with Python $pyver, not the ROS Humble 3.10 ABI."

    # Keep the default build flag-free so colcon_defaults.yaml governs.
    # Only explicit operator choices are passed through.
    if (( jobs != 4 )); then
        colcon_args+=(--parallel-workers "$jobs")
    fi
    if [[ -n $packages ]]; then
        # shellcheck disable=SC2206 # intentional word splitting of the list
        colcon_args+=(--packages-select $packages)
    fi

    started=$SECONDS
    set +e
    colcon "${colcon_args[@]}" 2>&1 | tee "$build_log"
    build_rc=${PIPESTATUS[0]}
    set -e

    if (( build_rc != 0 )); then
        failed=$(grep -oE 'Failed   <<< [^ ]+' "$build_log" | awk '{print $3}' | paste -sd' ' - || true)
        fail "colcon build failed (exit $build_rc)${failed:+ — failed package(s): $failed}. Full log: $build_log. The build stamp was not updated; fix and re-run (completed packages are skipped)."
    fi

    note "Build finished in $(( SECONDS - started ))s."
}

verify_install() {
    local dangling verify_out verify_rc
    local -a verify_packages=()

    [[ -r install/setup.bash ]] || fail 'install/setup.bash missing after build.'

    dangling=$(find install -xtype l -print 2>/dev/null | awk 'NR <= 20')
    [[ -z $dangling ]] || fail "Dangling symlinks remain in install/ after build:
$dangling"

    if [[ -n $packages ]]; then
        # shellcheck disable=SC2206 # intentional word splitting of the list
        verify_packages=($packages)
    else
        verify_packages=("${core_packages[@]}")
    fi

    verify_rc=0
    verify_out=$(
        set +u
        # shellcheck disable=SC1091
        source "$ros_setup"
        # shellcheck disable=SC1091
        source "$workspace/install/setup.bash"
        set -u
        for pkg in "${verify_packages[@]}"; do
            prefix=$(ros2 pkg prefix "$pkg" 2>/dev/null) || {
                printf '%s: ros2 pkg prefix failed\n' "$pkg"
                exit 1
            }
            if [[ $prefix != "$workspace/install/$pkg" ]]; then
                printf '%s: resolved to %s, expected %s\n' "$pkg" "$prefix" "$workspace/install/$pkg"
                exit 1
            fi
            printf '%s: %s\n' "$pkg" "$prefix"
        done
    ) || verify_rc=$?
    printf '%s\n' "$verify_out"
    (( verify_rc == 0 )) || fail 'Post-build package verification failed; the build stamp was not updated.'
}

write_build_stamp() {
    local stamp tmp_stamp

    # A partial build must not claim the whole workspace is current; the
    # deleted-file clean keys off the last successful full build.
    [[ -z $packages ]] || return 0

    stamp=$workspace/$stamp_rel
    tmp_stamp=$stamp.tmp.$$
    mkdir -p -- "$(dirname -- "$stamp")"
    {
        printf 'head=%s\n' "$head_sha"
        printf 'built_at=%s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)"
        printf 'scope=full\n'
        printf 'jobs=%s\n' "$jobs"
    } >"$tmp_stamp"
    mv -f -- "$tmp_stamp" "$stamp"
}

main() {
    set -euo pipefail

    parse_args "$@"
    cd -- "$workspace"

    check_environment
    acquire_lock
    check_running_guard
    check_disk_space
    update_sources
    load_package_map
    targeted_cleans
    build_workspace
    verify_install
    write_build_stamp

    note 'Build verified. Source the workspace with: source install/setup.bash'
}

if [[ ${BASH_SOURCE[0]} == "$0" ]]; then
    main "$@"
fi
