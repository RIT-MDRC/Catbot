"""Operational overrides change real script deadlines and keep hardware data separate."""

import json
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
from catbot_description.protocol import PROTOCOL_FILE, load_protocol
from catbot_supervisor_pi.homing import at_position
from catbot_supervisor_pi.rpi_configuration import OperationalSettings
from catbot_supervisor_pi.scripts import ScriptRunner, registry
from catbot_supervisor_pi.step import JobStep

NAMES = tuple(
    leg + joint for leg in ("fl", "fr", "bl", "br") for joint in ("a", "f", "k")
)


def test_clear_timeout_override_changes_when_script_fails():
    settings = OperationalSettings(clear_errors_timeout_seconds=0.8)
    steps = registry(settings)["clear_errors"].build(NAMES)
    step = next(step for step in steps if step.kind == "wait_clear")
    runner = ScriptRunner(
        SimpleNamespace(
            actuator_names=NAMES,
            body_fresh=lambda now: False,
            body_axes=dict,
        )
    )
    runner.start([step])
    runner.tick(1.0)
    runner.tick(1.79)
    assert not runner.error
    runner.tick(1.81)
    assert "wait_clear" in runner.error


def test_homing_overrides_clearance_delay_and_completion_budget():
    settings = OperationalSettings(
        front_flexion_clearance_degrees=12,
        homing_timeout_seconds=47,
        homing_delay_seconds=2,
        position_move_timeout_seconds=9,
    )
    steps = registry(settings)["home_robot"].build(NAMES)
    assert any(getattr(step, "positions", None) == (12, 12) for step in steps)
    assert all(step.timeout == 2 for step in steps if step.kind == "delay")
    assert all(step.timeout == 9 for step in steps if step.kind == "wait_position")
    assert all(step.timeout == 47 for step in steps if step.kind == "wait_cycle")


@pytest.mark.parametrize("value", [0, -1, float("nan"), float("inf"), True])
def test_invalid_operational_setting_rejected(value):
    with pytest.raises(ValueError, match="recovery_timeout_seconds"):
        replace(OperationalSettings(), recovery_timeout_seconds=value)


@pytest.mark.parametrize("value", [0, -1, float("nan"), float("inf"), True])
def test_invalid_enable_blend_rejected(value):
    with pytest.raises(ValueError, match="policy_enable_blend_seconds"):
        replace(OperationalSettings(), policy_enable_blend_seconds=value)


def test_configurable_settle_tolerances():
    body = {
        "a": SimpleNamespace(
            valid=True, position_degrees=0.7, velocity_degrees_per_second=0.6
        )
    }
    assert at_position(body, ["a"], [0], position_tolerance=1, velocity_tolerance=1)
    assert not at_position(
        body, ["a"], [0], position_tolerance=0.5, velocity_tolerance=1
    )
    assert not at_position(
        body, ["a"], [0], position_tolerance=1, velocity_tolerance=0.5
    )


def test_protocol_override_resolves_dbc_relative_to_selected_file(tmp_path):
    data = json.loads(PROTOCOL_FILE.read_text())
    # The bundled description protocol carries no DBC; Foundation
    # owns the CAN database and points the config at it.
    dbc = (
        Path(__file__).parents[2]
        / "foundation/foundation/component/motor/odrive-cansimple.dbc"
    )
    data["dbc_file"] = str(dbc)
    data["MotorState"]["HOMING"] = 42
    path = tmp_path / "protocol.json"
    path.write_text(json.dumps(data))
    assert load_protocol(path)["MotorState"]["HOMING"] == 42
    data["MotorState"]["IDLE"] = 42
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="duplicate"):
        load_protocol(path)


def test_stop_service_has_the_full_policy_cleanup_budget():
    settings = OperationalSettings(policy_stop_timeout_seconds=11)
    assert settings.apply_timeout(JobStep("policy", "stop")).timeout == 11


def test_startup_job_call_uses_start_restart_budget_instead_of_generic_step_timeout():
    settings = OperationalSettings(
        script_step_timeout_seconds=0.2, job_restart_timeout_seconds=8.0
    )
    startup = registry(settings)["startup"].build(NAMES)
    job = next(step for step in startup if step.kind == "job_start")
    assert job.timeout == settings.job_restart_timeout_seconds
