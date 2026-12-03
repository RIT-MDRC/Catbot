"""Pure validation and command construction for Orin system actions."""

import subprocess

import pytest
from catbot_supervisor.system_control import (
    schedule_system_action,
    system_action_command,
    system_action_refusal,
)

LEASE = 2.0


def allowed(**overrides):
    values = {
        "mode": "idle",
        "reason": "recovered",
        "script": "",
        "status_age": 0.1,
        "lease_timeout": LEASE,
    }
    values.update(overrides)
    return system_action_refusal(**values)


def test_disarmed_idle_is_allowed():
    assert allowed() == ""


def test_operator_emergency_is_allowed():
    assert allowed(mode="emergency", reason="operator emergency") == ""


@pytest.mark.parametrize(
    "mode", ["boot", "ready", "holding", "running", "degraded", "shutdown", ""]
)
def test_other_modes_are_refused(mode):
    refusal = allowed(mode=mode)
    assert "disarmed" in refusal and "operator emergency" in refusal


def test_non_operator_emergency_is_refused():
    refusal = allowed(mode="emergency", reason="Orin heartbeat lost")
    assert "non-operator" in refusal and "Orin heartbeat lost" in refusal


def test_missing_or_stale_pi_status_is_refused():
    assert "cannot verify" in allowed(status_age=None)
    assert "cannot verify" in allowed(status_age=LEASE + 0.01)
    assert "cannot verify" in allowed(status_age=-0.1)
    assert allowed(status_age=LEASE) == ""


def test_running_script_is_refused_even_when_safe():
    assert "still running" in allowed(script="startup")
    assert "still running" in allowed(
        mode="emergency", reason="operator emergency", script="emergency"
    )


def test_commands_use_the_service_file_and_a_detached_transient_unit():
    assert system_action_command("restart_ros") == [
        "sudo",
        "-n",
        "/usr/bin/systemd-run",
        "--on-active=2s",
        "--collect",
        "/usr/bin/systemctl",
        "restart",
        "catbot-orin.service",
    ]
    assert system_action_command("reboot_system") == [
        "sudo",
        "-n",
        "/usr/bin/systemd-run",
        "--on-active=2s",
        "--collect",
        "/usr/bin/systemctl",
        "reboot",
    ]
    with pytest.raises(ValueError):
        system_action_command("kill")


def test_schedule_reports_runner_detail():
    seen = {}

    def runner(command, **kwargs):
        seen["command"] = command
        seen["kwargs"] = kwargs
        return subprocess.CompletedProcess(command, 0, stdout="unit-1\n")

    assert schedule_system_action("restart_ros", runner) == "unit-1"
    assert seen["command"] == system_action_command("restart_ros")
    assert seen["kwargs"]["timeout"] == 10


def test_schedule_failures_become_value_errors():
    def failing(command, **kwargs):
        return subprocess.CompletedProcess(command, 1, stderr="not authorized")

    with pytest.raises(ValueError, match="not authorized"):
        schedule_system_action("reboot_system", failing)

    def missing(command, **kwargs):
        raise FileNotFoundError("sudo")

    with pytest.raises(ValueError, match="Could not schedule"):
        schedule_system_action("reboot_system", missing)
