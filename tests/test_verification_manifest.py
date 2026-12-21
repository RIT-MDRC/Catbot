"""Drift checks and negative controls for the verification manifest.

verification-manifest.json declares every verification step;
scripts/verify.py runs the local steps locally and in the CI unit
job. These tests pin the manifest to the workspace manifest test
inventory and the workflow wiring, and prove failures propagate.
"""

import importlib.util
import json
import sys
from pathlib import Path
from unittest.mock import Mock

import pytest
from nox.command import CommandFailed

PROJECT_ROOT_DIR = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    "verify", PROJECT_ROOT_DIR / "scripts/verify.py"
)
if SPEC is None or SPEC.loader is None:
    raise ImportError("cannot load scripts/verify.py")
verify = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(verify)


def load_verification():
    return verify.load_manifest(PROJECT_ROOT_DIR / "verification-manifest.json")


def step_by_name(manifest, name):
    return next(step for step in manifest["steps"] if step["name"] == name)


def command_tokens(step):
    return {part for command in step.get("commands", []) for part in command}


def test_manifest_declares_required_steps():
    manifest = load_verification()
    names = [step["name"] for step in manifest["steps"]]
    assert names == [
        "npm-tests",
        "build-wrapper-smoke",
        "workspace-manifest-drift",
        "unit-tests",
        "supervisor-coverage",
        "ruff-check",
        "ruff-format",
        "suppression-ban",
        "ty-check",
        "ros-build",
    ]
    assert step_by_name(manifest, "ros-build")["scope"] == "ci-only"
    assert all(
        step["scope"] == "local"
        for step in manifest["steps"]
        if step["name"] != "ros-build"
    )
    assert ["npm", "test"] in step_by_name(manifest, "npm-tests")["commands"]
    assert step_by_name(manifest, "ros-build")["commands"] == [
        ["bash", "scripts/verify-ros-build.sh"]
    ]


def test_unit_step_matches_workspace_manifest_inventory():
    workspace = json.loads((PROJECT_ROOT_DIR / "workspace-manifest.json").read_text())
    verification = load_verification()
    declared = set()
    for name in ("workspace-manifest-drift", "unit-tests"):
        declared |= command_tokens(step_by_name(verification, name))
    missing = set(workspace["ci_unit_tests"]) - declared
    assert not missing, f"workspace CI tests not in verification steps: {missing}"
    test_tokens = {
        token
        for token in declared
        if token.startswith(("src/", "tests/")) and "test" in token
    }
    stale = test_tokens - set(workspace["ci_unit_tests"])
    assert not stale, f"verification test paths not in workspace manifest: {stale}"


def test_workflow_unit_job_calls_runner_and_ros_job_keeps_colcon():
    workflow = (PROJECT_ROOT_DIR / ".github/workflows/policy.yml").read_text()
    assert "scripts/verify.py" in workflow
    assert "bash scripts/verify-ros-build.sh" in workflow
    assert (
        "colcon build --base-paths src"
        in (PROJECT_ROOT_DIR / "scripts/verify-ros-build.sh").read_text()
    )
    # The workflow must not re-declare the unit test list the
    # verification manifest owns.
    assert "test_odrive_position.py" not in workflow
    assert "supervisor-coverage.json" not in workflow.split("ros:")[0]


def test_ci_only_steps_skipped_by_default():
    steps = verify.select_steps(load_verification()["steps"])
    assert "ros-build" not in [step["name"] for step in steps]
    steps = verify.select_steps(load_verification()["steps"], include_ci_only=True)
    assert "ros-build" in [step["name"] for step in steps]


def manifest_with(step):
    return {"schema_version": 1, "steps": [step]}


def test_failing_step_propagates_nonzero(tmp_path):
    manifest = manifest_with({
        "name": "boom",
        "scope": "local",
        "commands": [[sys.executable, "-c", "raise SystemExit(7)"]],
    })
    verify.validate_manifest(manifest)
    session = Mock()
    session.run.side_effect = CommandFailed("exit 7")
    with pytest.raises(CommandFailed):
        verify.run_manifest(manifest, session, root=tmp_path)
    session.run.assert_called_once_with(
        *manifest["steps"][0]["commands"][0], external=True
    )


def test_missing_or_unknown_command_fails():
    with pytest.raises(verify.ManifestError):
        verify.validate_manifest(
            manifest_with({"name": "empty", "scope": "local", "commands": []})
        )
    with pytest.raises(verify.ManifestError):
        verify.validate_manifest(manifest_with({"name": "none", "scope": "local"}))
    with pytest.raises(verify.ManifestError):
        verify.validate_manifest(
            manifest_with({"name": "bad", "scope": "local", "commands": [["ok"], []]})
        )
    with pytest.raises(verify.ManifestError):
        verify.select_steps(load_verification()["steps"], names=["no-such-step"])
    assert verify.main(["--step", "no-such-step"]) == 2


def test_coverage_floor_failure_fails_runner(tmp_path):
    report = tmp_path / "coverage.json"
    report.write_text(json.dumps({"totals": {"percent_covered": 42.0}}))
    manifest = manifest_with({
        "name": "covered",
        "scope": "local",
        "commands": [[sys.executable, "-c", "pass"]],
        "coverage": {"report": "coverage.json", "floor_percent": 90},
    })
    verify.validate_manifest(manifest)
    assert verify.run_manifest(manifest, Mock(), root=tmp_path) == 1

    report.write_text(json.dumps({"totals": {"percent_covered": 95.0}}))
    assert verify.run_manifest(manifest, Mock(), root=tmp_path) == 0

    report.unlink()
    assert verify.run_manifest(manifest, Mock(), root=tmp_path) == 1


def test_duplicate_and_bad_scope_rejected():
    manifest = load_verification()
    manifest["steps"].append(dict(manifest["steps"][0]))
    with pytest.raises(verify.ManifestError):
        verify.validate_manifest(manifest)
    with pytest.raises(verify.ManifestError):
        verify.validate_manifest(
            manifest_with({"name": "x", "scope": "sometimes", "commands": [["true"]]})
        )


def test_ruff_steps_are_repo_wide():
    manifest = load_verification()
    for name in ("ruff-check", "ruff-format"):
        commands = step_by_name(manifest, name)["commands"]
        assert commands[0][-1] == ".", f"{name} must lint the whole repo"
    ban = step_by_name(manifest, "suppression-ban")["commands"]
    assert ban == [["python3", "scripts/check_suppression_ban.py"]]


def test_shell_steps_rejected():
    with pytest.raises(verify.ManifestError, match="shell is unsupported"):
        verify.validate_manifest(
            manifest_with({
                "name": "shell",
                "scope": "local",
                "shell": "echo unsafe",
                "commands": [["echo", "safe"]],
            })
        )


def test_command_arguments_are_preserved(tmp_path):
    session = Mock()
    command = ["echo", "literal; $(touch injected)", "two words"]
    manifest = manifest_with({"name": "argv", "scope": "local", "commands": [command]})
    assert verify.run_manifest(manifest, session, root=tmp_path) == 0
    session.run.assert_called_once_with(*command, external=True)
    session.chdir.assert_called_once_with(tmp_path)
