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
import importlib
import json
import logging
import sys
from collections.abc import Sequence
from pathlib import Path
from typing import TYPE_CHECKING, TypedDict, cast

if TYPE_CHECKING:
    import nox

PROJECT_ROOT_DIR = Path(__file__).resolve().parents[1]
logger = logging.getLogger(__name__)
DEFAULT_MANIFEST = PROJECT_ROOT_DIR / "verification-manifest.json"
SCOPES = ("local", "ci-only")
MAX_COVERAGE_PERCENT = 100


class ManifestError(ValueError):
    """verification-manifest.json is malformed."""


class StepCoverage(TypedDict, total=False):
    report: str
    floor_percent: float | None


class Step(TypedDict, total=False):
    name: str
    scope: str
    commands: list[list[str]]
    coverage: StepCoverage


class Manifest(TypedDict, total=False):
    schema_version: int
    steps: list[Step]


def _validate_coverage(coverage: object, name: str) -> None:
    if coverage is not None:
        if not isinstance(coverage, dict) or not coverage.get("report"):
            raise ManifestError(f"step {name}: coverage needs a report path")
        floor = coverage.get("floor_percent")
        if floor is not None and (
            not isinstance(floor, (int, float))
            or isinstance(floor, bool)
            or not 0 <= floor <= MAX_COVERAGE_PERCENT
        ):
            raise ManifestError(
                f"step {name}: coverage floor_percent must be null or 0-100"
            )


def _validate_step(step: object, seen: set[str]) -> None:
    if not isinstance(step, dict):
        raise ManifestError("each step must be an object")
    name = step.get("name")
    if not isinstance(name, str) or not name:
        raise ManifestError("each step needs a non-empty name")
    if name in seen:
        raise ManifestError(f"duplicate step name: {name}")
    seen.add(name)
    if step.get("scope") not in SCOPES:
        raise ManifestError(f"step {name}: scope must be one of {SCOPES}")
    commands = step.get("commands")
    if "shell" in step:
        raise ManifestError(f"step {name}: shell is unsupported; use commands")
    if not isinstance(commands, list) or not commands:
        raise ManifestError(f"step {name}: commands must be a non-empty list")
    for command in commands:
        if (
            not isinstance(command, list)
            or not command
            or not all(isinstance(part, str) and part for part in command)
        ):
            raise ManifestError(
                f"step {name}: each command must be a non-empty "
                "list of non-empty strings"
            )
    _validate_coverage(step.get("coverage"), name)


def validate_manifest(manifest: object) -> list[Step]:
    if not isinstance(manifest, dict):
        raise ManifestError("manifest must be a JSON object")
    if manifest.get("schema_version") != 1:
        raise ManifestError("manifest schema_version must be 1")
    steps = manifest.get("steps")
    if not isinstance(steps, list) or not steps:
        raise ManifestError("manifest steps must be a non-empty list")
    seen: set[str] = set()
    for step in steps:
        _validate_step(step, seen)
    return cast("list[Step]", steps)


def load_manifest(path: str | Path = DEFAULT_MANIFEST) -> Manifest:
    try:
        manifest = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise ManifestError(f"cannot read manifest {path}: {error}") from error
    validate_manifest(manifest)
    return cast("Manifest", manifest)


def select_steps(
    steps: list[Step],
    names: Sequence[str] = (),
    include_ci_only: bool = False,
) -> list[Step]:
    if names:
        by_name = {step["name"]: step for step in steps}
        unknown = [name for name in names if name not in by_name]
        if unknown:
            raise ManifestError(f"unknown verification step(s): {', '.join(unknown)}")
        return [by_name[name] for name in names]
    return [step for step in steps if include_ci_only or step["scope"] != "ci-only"]


def check_coverage_floor(step: Step, root: Path = PROJECT_ROOT_DIR) -> str | None:
    """Return an error message when the declared floor is not met."""
    coverage = step.get("coverage")
    if not coverage:
        return None
    floor = coverage.get("floor_percent")
    if floor is None:
        return None
    report_path = Path(root) / coverage["report"]
    try:
        report = json.loads(report_path.read_text())
        percent = report["totals"]["percent_covered"]
    except (OSError, json.JSONDecodeError, KeyError, TypeError) as error:
        return (
            f"step {step['name']}: cannot read coverage report {report_path}: {error}"
        )
    if percent < floor:
        return (
            f"step {step['name']}: coverage {percent:.2f}% is below "
            f"the declared floor {floor}%"
        )
    logger.info("step %s: coverage %.2f%% >= floor %s%%", step["name"], percent, floor)
    return None


def run_step(step: Step, session: "nox.Session", root: Path = PROJECT_ROOT_DIR) -> int:
    logger.info("== verification step: %s (%s)", step["name"], step["scope"])
    session.chdir(root)
    for command in step["commands"]:
        session.run(*command, external=True)
    error = check_coverage_floor(step, root=root)
    if error:
        logger.error(error)
        return 1
    return 0


def run_manifest(
    manifest: Manifest,
    session: "nox.Session",
    names: Sequence[str] = (),
    include_ci_only: bool = False,
    root: Path = PROJECT_ROOT_DIR,
) -> int:
    steps = select_steps(manifest["steps"], names, include_ci_only)
    for step in steps:
        code = run_step(step, session, root=root)
        if code != 0:
            logger.error("verification failed at step %s (exit %s)", step["name"], code)
            return code
    logger.info("verification passed: %s step(s)", len(steps))
    return 0


def main(
    argv: list[str] | None = None, session: "nox.Session | None" = None
) -> int | str | None:
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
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
        return _run(args, argv, session)
    except ManifestError as error:
        return manifest_error_exit(error)


def _run(
    args: argparse.Namespace, argv: list[str] | None, session: "nox.Session | None"
) -> int | str | None:
    manifest = load_manifest(args.manifest)
    if args.list:
        for step in manifest["steps"]:
            logger.info("%s\t%s", step["name"], step["scope"])
        return 0
    select_steps(manifest["steps"], args.steps, args.include_ci_only)
    if session is None:
        return _run_nox(argv)
    return run_manifest(
        manifest,
        session,
        names=args.steps,
        include_ci_only=args.include_ci_only,
        root=Path(args.manifest).resolve().parent,
    )


def _run_nox(argv: list[str] | None) -> int | str | None:
    nox = importlib.import_module("nox")
    original_argv = sys.argv
    sys.argv = [
        "nox",
        "--noxfile",
        str(PROJECT_ROOT_DIR / "noxfile.py"),
        "--session",
        "verify",
        "--",
        *(sys.argv[1:] if argv is None else argv),
    ]
    try:
        nox.main()
    except SystemExit as error:
        return error.code
    finally:
        sys.argv = original_argv
    return 0


def manifest_error_exit(error: ManifestError) -> int:
    logger.error("verification manifest error: %s", error)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
