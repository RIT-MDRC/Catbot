#!/usr/bin/env python3
"""Run the verification steps declared in verification-manifest.json.

Local runs and the CI unit job execute the same declared local steps
through this runner, so local proof and CI proof cannot drift apart.
Steps declared ``ci-only`` (the ROS colcon build, which needs the
Humble container) are skipped unless ``--include-ci-only`` is given.

A step may declare a coverage floor::

    "coverage": {"report": "supervisor-coverage.json", "floor_percent": 90}

After the step's commands pass, the runner reads the coverage.py JSON
report and fails the step when total coverage is below the floor. A
``null`` floor means the report is published without a gate; floors
are declared only where a floor already exists.
"""

import argparse
import json
import shlex
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MANIFEST = ROOT / "verification-manifest.json"
SCOPES = ("local", "ci-only")
MAX_COVERAGE_PERCENT = 100


class ManifestError(ValueError):
    """verification-manifest.json is malformed."""


def _validate_coverage(step: dict[str, object], name: str) -> None:
    coverage = step.get("coverage")
    if coverage is not None:
        if not isinstance(coverage, dict) or not coverage.get("report"):
            msg = f"step {name}: coverage needs a report path"
            raise ManifestError(msg)
        floor = coverage.get("floor_percent")
        if floor is not None and (
            not isinstance(floor, (int, float))
            or isinstance(floor, bool)
            or not 0 <= floor <= MAX_COVERAGE_PERCENT
        ):
            msg = f"step {name}: coverage floor_percent must be null or 0-100"
            raise ManifestError(msg)


def _validate_step(step: dict[str, object], seen: set[str]) -> None:
    if not isinstance(step, dict):
        msg = "each step must be an object"
        raise ManifestError(msg)
    name = step.get("name")
    if not isinstance(name, str) or not name:
        msg = "each step needs a non-empty name"
        raise ManifestError(msg)
    if name in seen:
        msg = f"duplicate step name: {name}"
        raise ManifestError(msg)
    seen.add(name)
    if step.get("scope") not in SCOPES:
        msg = f"step {name}: scope must be one of {SCOPES}"
        raise ManifestError(msg)
    commands = step.get("commands")
    shell = step.get("shell")
    if bool(commands) == bool(shell):
        msg = f"step {name}: declare exactly one of commands or shell"
        raise ManifestError(msg)
    if commands is not None:
        if not isinstance(commands, list) or not commands:
            msg = f"step {name}: commands must be a non-empty list"
            raise ManifestError(msg)
        for command in commands:
            if (
                not isinstance(command, list)
                or not command
                or not all(isinstance(part, str) and part for part in command)
            ):
                msg = (
                    f"step {name}: each command must be a non-empty "
                    "list of non-empty strings"
                )
                raise ManifestError(msg)
    if shell is not None and (not isinstance(shell, str) or not shell):
        msg = f"step {name}: shell must be a non-empty string"
        raise ManifestError(msg)
    _validate_coverage(step, name)


def validate_manifest(manifest: dict[str, object]) -> list[dict[str, object]]:
    if not isinstance(manifest, dict):
        msg = "manifest must be a JSON object"
        raise ManifestError(msg)
    if manifest.get("schema_version") != 1:
        msg = "manifest schema_version must be 1"
        raise ManifestError(msg)
    steps = manifest.get("steps")
    if not isinstance(steps, list) or not steps:
        msg = "manifest steps must be a non-empty list"
        raise ManifestError(msg)
    seen = set()
    for step in steps:
        _validate_step(step, seen)
    return steps


def load_manifest(path: str = DEFAULT_MANIFEST) -> dict[str, object]:
    try:
        manifest = json.loads(Path(path).read_text())
    except (OSError, json.JSONDecodeError) as error:
        msg = f"cannot read manifest {path}: {error}"
        raise ManifestError(msg) from error
    validate_manifest(manifest)
    return manifest


def select_steps(
    steps: list[str], names: tuple = (), include_ci_only: bool = False
) -> list[dict[str, object]]:
    if names:
        by_name = {step["name"]: step for step in steps}
        unknown = [name for name in names if name not in by_name]
        if unknown:
            msg = f"unknown verification step(s): {', '.join(unknown)}"
            raise ManifestError(msg)
        return [by_name[name] for name in names]
    return [step for step in steps if include_ci_only or step["scope"] != "ci-only"]


def check_coverage_floor(step: dict[str, object], root: Path = ROOT) -> str | None:
    """Return an error message when the declared floor is not met."""
    coverage = step.get("coverage")
    if not coverage or coverage.get("floor_percent") is None:
        return None
    report_path = Path(root) / coverage["report"]
    try:
        report = json.loads(report_path.read_text())
        percent = report["totals"]["percent_covered"]
    except (OSError, json.JSONDecodeError, KeyError, TypeError) as error:
        return (
            f"step {step['name']}: cannot read coverage report {report_path}: {error}"
        )
    floor = coverage["floor_percent"]
    if percent < floor:
        return (
            f"step {step['name']}: coverage {percent:.2f}% is below "
            f"the declared floor {floor}%"
        )
    print(f"step {step['name']}: coverage {percent:.2f}% >= floor {floor}%")
    return None


def run_step(step: dict[str, object], root: Path = ROOT) -> int:
    print(f"== verification step: {step['name']} ({step['scope']})", flush=True)
    if step.get("shell"):
        print(f"+ {step['shell']}", flush=True)
        result = subprocess.run(step["shell"], check=False, shell=True, cwd=root)
        if result.returncode != 0:
            return result.returncode
    else:
        for command in step["commands"]:
            print(f"+ {shlex.join(command)}", flush=True)
            try:
                result = subprocess.run(command, check=False, cwd=root)
            except OSError as error:
                print(
                    f"step {step['name']}: cannot run {command[0]}: {error}",
                    file=sys.stderr,
                )
                return 127
            if result.returncode != 0:
                return result.returncode
    error = check_coverage_floor(step, root=root)
    if error:
        print(error, file=sys.stderr)
        return 1
    return 0


def run_manifest(
    manifest: dict[str, object],
    names: tuple = (),
    include_ci_only: bool = False,
    root: Path = ROOT,
) -> int:
    steps = select_steps(manifest["steps"], names, include_ci_only)
    for step in steps:
        code = run_step(step, root=root)
        if code != 0:
            print(
                f"verification failed at step {step['name']} (exit {code})",
                file=sys.stderr,
            )
            return code
    print(f"verification passed: {len(steps)} step(s)")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", default=str(DEFAULT_MANIFEST))
    parser.add_argument(
        "--step",
        action="append",
        dest="steps",
        default=[],
        help="run only this step (repeatable)",
    )
    parser.add_argument(
        "--include-ci-only",
        action="store_true",
        help="also run ci-only steps (needs the CI environment)",
    )
    parser.add_argument(
        "--list", action="store_true", help="list declared steps and exit"
    )
    args = parser.parse_args(argv)
    try:
        manifest = load_manifest(args.manifest)
        if args.list:
            for step in manifest["steps"]:
                print(f"{step['name']}\t{step['scope']}")
            return 0
        return run_manifest(
            manifest,
            names=args.steps,
            include_ci_only=args.include_ci_only,
            root=Path(args.manifest).resolve().parent,
        )
    except ManifestError as error:
        print(f"verification manifest error: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
