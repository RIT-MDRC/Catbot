from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest
from catbot_supervisor_pi.scripts import (
    ScriptRunner,
    Step,
    arm_steps,
    enable_policy_steps,
    maintenance,
    registry,
    zero_position,
)


def test_arm_only_requests_closed_loop_and_waits_for_readiness():
    assert arm_steps(("flf", "frf")) == [
        Step("motor", "state", ("flf",), 8),
        Step("wait_ready", names=("flf",)),
        Step("motor", "state", ("frf",), 8),
        Step("wait_ready", names=("frf",)),
    ]


@pytest.mark.parametrize(
    "name",
    [
        "startup",
        "restart_policy",
        "home",
        "home_robot",
        "calibrate",
        "full_calibrate",
        "clear_errors",
        "sample_home",
        "sample_calibrate",
    ],
)
def test_builtin_arming_never_reconfigures_or_overwrites_motor_targets(name):
    names = tuple(
        f"{leg}{joint}" for leg in ("fl", "fr", "bl", "br") for joint in ("a", "f", "k")
    )
    steps = registry()[name](names)
    assert any(s.kind == "motor" and s.state == 8 for s in steps)
    reconfiguring = [
        s
        for s in steps
        if s.kind == "motor"
        and s.operation
        in ("trajectory", "trajectory_cap", "trajectory_default", "hold")
    ]
    if name in ("calibrate", "full_calibrate"):
        # Calibration deliberately pushes Foundation's trajectory config as
        # its first step (speed-capped, before any motion) and restores the
        # profile defaults as its last step; arming itself never does.
        assert reconfiguring == [steps[0], steps[-1]]
        assert steps[0].operation == "trajectory_cap"
        assert steps[-1].operation == "trajectory_default"
    else:
        # Includes startup/restart_policy: starting policy must not reset
        # operator speed/acceleration to profile defaults.
        assert not reconfiguring


def test_calibration_speed_cap_comes_from_operational_settings():
    from catbot_supervisor_pi.rpi_configuration import OperationalSettings

    names = tuple(
        f"{leg}{joint}" for leg in ("fl", "fr", "bl", "br") for joint in ("a", "f", "k")
    )
    settings = OperationalSettings(calibration_speed_cap_motor_turns_s=7.5)
    steps = registry(settings)["calibrate"](names)
    assert steps[0].operation == "trajectory_cap" and steps[0].value == 7.5
    with pytest.raises(ValueError):
        registry(OperationalSettings(calibration_speed_cap_motor_turns_s=0))


def test_calibration_accel_cap_comes_from_operational_settings():
    from catbot_supervisor_pi.rpi_configuration import OperationalSettings

    names = tuple(
        f"{leg}{joint}" for leg in ("fl", "fr", "bl", "br") for joint in ("a", "f", "k")
    )
    settings = OperationalSettings(
        calibration_speed_cap_motor_turns_s=7.5,
        calibration_accel_cap_motor_turns_s2=12.5,
    )
    for script in ("calibrate", "full_calibrate"):
        steps = registry(settings)[script](names)
        assert steps[0].operation == "trajectory_cap"
        assert steps[0].value == 7.5
        assert steps[0].accel_value == 12.5
    with pytest.raises(ValueError):
        registry(OperationalSettings(calibration_accel_cap_motor_turns_s2=0))


def test_runner_waits_for_service_and_confirmation_then_advances():
    future = Future()
    finished = Future()
    finished.set_result(SimpleNamespace(success=True))
    dispatch = Mock(side_effect=[None, future, finished])
    satisfied = Mock(return_value=False)
    idle, wait, hold = (
        Step("motor", "idle"),
        Step("wait_state", state=1),
        Step("motor", "hold"),
    )
    runner = ScriptRunner(dispatch, satisfied)
    runner.start([idle, wait, hold])
    runner.tick(0)
    runner.tick(0.1)
    runner.tick(0.15)
    assert dispatch.call_args_list == [call(idle, 0), call(idle, 0.1)]
    satisfied.assert_not_called()
    future.set_result(SimpleNamespace(success=True))
    runner.tick(0.2)
    runner.tick(0.3)
    satisfied.assert_called_once_with(wait, 0.3)
    assert dispatch.call_count == 2
    assert runner.active
    satisfied.return_value = True
    runner.tick(0.4)
    runner.tick(0.5)
    assert dispatch.call_args_list == [call(idle, 0), call(idle, 0.1), call(hold, 0.5)]
    assert not runner.active
    assert not runner.error


def test_runner_passes_tick_now_to_dispatch_satisfied_and_timeout_detail():
    seen = []
    future = Future()
    future.set_result(SimpleNamespace(success=True))

    def dispatch(step, now):
        seen.append(("dispatch", step.kind, now))
        return future

    def satisfied(step, now):
        seen.append(("satisfied", step.kind, now))
        return False

    def describe(step, now):
        seen.append(("describe", step.kind, now))
        return "same-now timeout"

    runner = ScriptRunner(dispatch, satisfied, describe)
    runner.start(
        [
            Step("motor", "idle", timeout=1.0),
            Step("wait_state", state=1, timeout=1.0),
        ]
    )
    runner.tick(10.0)
    runner.tick(10.25)
    runner.tick(11.25)
    assert seen == [
        ("dispatch", "motor", 10.0),
        ("satisfied", "wait_state", 10.25),
        ("describe", "wait_state", 11.25),
    ]
    assert runner.error == "same-now timeout"


@pytest.mark.parametrize("kind", ["service", "wait"])
def test_script_timeouts_fail_instead_of_claiming_success(kind):
    dispatch = Mock(return_value=Future())
    runner = ScriptRunner(dispatch, lambda step, now: False)
    timed = Step("motor" if kind == "service" else "wait_state", timeout=1)
    runner.start([timed, Step("motor", "hold")])
    runner.tick(0)
    runner.tick(1)
    runner.tick(2)
    assert not runner.active
    assert "timed out" in runner.error
    assert dispatch.call_args_list == ([call(timed, 0)] if kind == "service" else [])


@pytest.mark.parametrize("failure", ["response", "exception"])
def test_failed_service_never_dispatches_followup_work(failure):
    future = Future()
    if failure == "response":
        future.set_result(SimpleNamespace(success=False, message="CAN failed"))
    else:
        future.set_exception(OSError("CAN failed"))
    dispatch = Mock(return_value=future)
    runner = ScriptRunner(dispatch, lambda step, now: True)
    arm = Step("motor", "state", state=8)
    runner.start([arm, Step("motor", "hold")])
    runner.tick(0)
    runner.tick(0.1)
    assert not runner.active
    assert runner.error == "CAN failed"
    dispatch.assert_called_once_with(arm, 0)


def test_emergency_dispatches_idle_without_waiting_for_pending_service():
    pending = Future()
    idle_result = Future()
    idle_result.set_result(SimpleNamespace(success=True))
    dispatch = Mock(side_effect=[pending, idle_result])
    runner = ScriptRunner(dispatch, lambda step, now: True)
    arm = Step("motor", "state", state=8)
    runner.start([arm, Step("motor", "hold")])
    runner.tick(1)
    assert not pending.done()
    runner.start(registry()["emergency"](("a",)))
    runner.tick(1.1)
    assert dispatch.call_args_list == [
        call(arm, 1),
        call(Step("motor", "emergency"), 1.1),
    ]
    # A late reply from the replaced script must not resume its remaining work.
    pending.set_result(SimpleNamespace(success=True))
    runner.tick(1.2)
    runner.tick(1.3)
    assert dispatch.call_count == 2
    assert not runner.active
    assert not runner.error


def test_script_registry_and_axis_order_are_extensible(monkeypatch):
    monkeypatch.setattr(
        "catbot_supervisor_pi.scripts.entry_points",
        lambda **kwargs: [
            SimpleNamespace(
                name="custom", load=lambda: lambda names: [Step("job_start", "record")]
            )
        ],
    )
    scripts = registry()
    assert scripts["custom"](())[0].operation == "record"
    steps = maintenance(("a", "b"), 4)
    assert steps[0].operation == "idle"
    calibration = [s for s in steps if s.operation == "state" and s.state == 4]
    assert [s.names for s in calibration] == [("a",), ("b",)]
    assert all(s.names for s in steps if s.operation == "state" and s.state == 8)
    assert scripts["emergency"](())[0].operation == "emergency"


def test_plugins_cannot_replace_emergency(monkeypatch):
    monkeypatch.setattr(
        "catbot_supervisor_pi.scripts.entry_points",
        lambda **kwargs: [SimpleNamespace(name="emergency")],
    )
    with pytest.raises(ValueError):
        registry()


def test_operator_confirmation_is_specific_and_consumed_once():
    dispatch = Mock(return_value=Future())
    runner = ScriptRunner(dispatch, Mock())
    runner.start([Step("wait_operator", "Check clearance"), Step("motor", "hold")])
    with pytest.raises(ValueError):
        runner.respond("early", 0)
    runner.tick(0)
    token = runner.prompt["id"]
    runner.tick(0.1)
    dispatch.assert_not_called()
    with pytest.raises(ValueError):
        runner.respond("stale", 0.2)
    runner.respond(token, 0.2)
    with pytest.raises(ValueError):
        runner.respond(token, 0.3)
    runner.tick(0.3)
    dispatch.assert_called_once_with(Step("motor", "hold"), 0.3)


def test_prompt_timeout_and_preemption_reject_old_confirmation():
    runner = ScriptRunner(Mock(), Mock())
    prompt = Step("wait_operator", "Check setup", timeout=1)
    runner.start([prompt])
    runner.tick(0)
    token = runner.prompt["id"]
    with pytest.raises(ValueError, match="expired"):
        runner.respond(token, 1)
    runner.tick(1)
    assert not runner.active
    assert runner.prompt is None
    runner.start([prompt])
    runner.tick(2)
    assert runner.prompt["id"] != token
    runner.start(registry()["emergency"](()))
    with pytest.raises(ValueError):
        runner.respond(token, 2.1)
    assert runner.prompt is None


@pytest.mark.parametrize("script,state", [("sample_home", 11), ("sample_calibrate", 4)])
def test_sample_requires_confirmation_before_each_axis_operation(script, state):
    steps = registry()[script](("a", "b"))
    operations = [
        i for i, s in enumerate(steps) if s.operation == "state" and s.state == state
    ]
    assert [steps[i].names for i in operations] == [("a",), ("b",)]
    assert all(steps[i - 1].kind == "wait_operator" for i in operations)
    assert len([s for s in steps if s.kind == "wait_operator"]) == 2


def test_buffer_waits_full_duration_without_dispatch_and_can_be_preempted():
    dispatch = Mock(return_value=Future())
    runner = ScriptRunner(dispatch, Mock())
    runner.start([Step("delay", timeout=15.0), Step("motor", "hold")])
    runner.tick(10)
    runner.tick(24.99)
    dispatch.assert_not_called()
    runner.tick(25)
    assert not runner.error
    runner.tick(25.01)
    dispatch.assert_called_once_with(Step("motor", "hold"), 25.01)
    runner.start([Step("delay", timeout=15.0)])
    runner.tick(30)
    runner.start([Step("motor", "idle")])
    runner.tick(30.01)
    assert dispatch.call_args == call(Step("motor", "idle"), 30.01)


def test_enable_policy_steps_start_a_stopped_policy_without_touching_limits():
    # No trajectory step: operator speed/acceleration stays as set.
    assert enable_policy_steps(("a", "b"), policy_present=False) == [
        Step("job_start", "policy"),
        Step("wait_policy_ready"),
    ]


def test_enable_policy_steps_never_restart_a_present_policy():
    # Present covers starting and running: the wait observes readiness
    # without starting the worker again or touching speed/acceleration.
    assert enable_policy_steps(("a",), policy_present=True) == [
        Step("wait_policy_ready"),
    ]


def _enable_runner(policy_present, ready, dispatched):
    from catbot_supervisor_pi.rpi_configuration import OperationalSettings

    def dispatch(step, now):
        dispatched.append(step)
        future = Future()
        future.set_result(SimpleNamespace(success=True))
        return future

    def satisfied(step, now):
        assert step.kind == "wait_policy_ready"
        return ready["value"]

    settings = OperationalSettings(policy_startup_timeout_seconds=10.0)
    runner = ScriptRunner(dispatch, satisfied)
    runner.start(
        [
            settings.step(step)
            for step in enable_policy_steps(("a",), policy_present=policy_present)
        ]
    )
    return runner


def test_enable_sequence_waits_for_readiness_then_completes():
    ready, dispatched = {"value": False}, []
    runner = _enable_runner(False, ready, dispatched)
    runner.tick(0.0)
    assert [(step.kind, step.operation) for step in dispatched] == [
        ("job_start", "policy"),
    ]
    runner.tick(0.02)
    runner.tick(5.0)
    assert runner.active and not runner.error
    ready["value"] = True
    runner.tick(5.02)
    assert not runner.active and not runner.error


def test_enable_sequence_for_present_policy_dispatches_no_start():
    ready, dispatched = {"value": False}, []
    runner = _enable_runner(True, ready, dispatched)
    runner.tick(0.0)
    runner.tick(1.0)
    assert dispatched == []
    assert runner.active and not runner.error
    ready["value"] = True
    runner.tick(1.02)
    assert not runner.active and not runner.error


def test_enable_sequence_readiness_timeout_is_an_error_not_a_completion():
    ready, dispatched = {"value": False}, []
    runner = _enable_runner(False, ready, dispatched)
    runner.tick(0.0)
    runner.tick(0.02)
    runner.tick(0.04)
    runner.tick(10.05)
    assert not runner.active
    assert "wait_policy_ready" in runner.error


def test_enable_sequence_job_start_failure_stops_the_sequence():
    def dispatch(step, now):
        future = Future()
        if step.kind == "job_start":
            future.set_result(
                SimpleNamespace(success=False, message="Preflight failed")
            )
        else:
            future.set_result(SimpleNamespace(success=True))
        return future

    runner = ScriptRunner(dispatch, lambda step, now: True)
    runner.start(enable_policy_steps(("a",), policy_present=False))
    runner.tick(0.0)
    runner.tick(0.02)
    assert not runner.active
    assert runner.error == "Preflight failed"


def test_zero_scripts_target_selected_motor_and_wait_for_settled_feedback():
    names = tuple(
        f"{leg}{joint}" for leg in ("fl", "fr", "bl", "br") for joint in ("a", "f", "k")
    )
    from catbot_supervisor_pi.rpi_configuration import OperationalSettings

    settings = OperationalSettings(
        zero_ready_timeout_seconds=6.0, position_move_timeout_seconds=9.0
    )
    scripts = registry(settings)
    steps = scripts["zero_flk"](names)
    assert steps == [
        Step("wait_ready", names=names, timeout=6.0),
        Step("position_armed", names=("flk",), positions=(0.0,)),
        Step("wait_position", names=("flk",), positions=(0.0,), timeout=9.0),
    ]
    all_steps = scripts["zero_all"](names)
    assert all_steps == [
        Step("position", names=names, positions=(0.0,) * len(names)),
        Step("wait_ready", names=names, timeout=6.0),
        Step("wait_position", names=names, positions=(0.0,) * len(names), timeout=9.0),
    ]
    assert scripts["zero_bra"](names)[1].names == ("bra",)
    with pytest.raises(ValueError):
        scripts["zero_flk"](("fra",))
    with pytest.raises(ValueError):
        zero_position(("flk",), ("flk", "flk"))


@pytest.mark.parametrize(
    "name,job", [("startup", "job_start"), ("restart_policy", "job_restart")]
)
def test_policy_process_starts_only_after_every_axis_is_armed(name, job):
    names = ("axis1", "axis2", "axis3")
    steps = registry()[name](names)
    start = next(i for i, step in enumerate(steps) if step.kind == job)
    armed = {
        axis
        for step in steps[:start]
        if step.kind == "wait_ready"
        for axis in step.names
    }
    assert armed == set(names)
    assert not any(step.kind == "motor" for step in steps[start + 1 :])


def test_clear_errors_clears_policy_latch_after_stopping_and_hardware_maintenance():
    steps = registry()["clear_errors"](("axis",))
    assert steps[0].kind == "job_stop"
    assert steps[-1].kind == "job_clear_errors"
    assert all(step.kind != "job_start" for step in steps)


def _cleanup_runner(dispatched, fail_operations=()):
    def dispatch(step, now):
        dispatched.append(step)
        future = Future()
        if step.operation in fail_operations:
            future.set_result(
                SimpleNamespace(success=False, message=f"{step.operation} failed")
            )
        else:
            future.set_result(SimpleNamespace(success=True))
        return future

    return ScriptRunner(dispatch, lambda step, now: True)


def test_cleanup_runs_after_failure_and_preserves_original_error():
    dispatched = []
    runner = _cleanup_runner(dispatched, fail_operations=("state",))
    runner.start(
        [
            Step("motor", "trajectory_cap", ("a",)),
            Step("motor", "state", ("a",), 11),
            Step("motor", "hold"),
            Step("motor", "trajectory_default", ("a",), cleanup=True),
        ]
    )
    for tick in range(5):
        runner.tick(tick * 0.02)
    assert [step.operation for step in dispatched] == [
        "trajectory_cap",
        "state",
        "trajectory_default",
    ]
    assert not runner.active
    assert runner.error == "state failed"


def test_cleanup_runs_after_timeout_and_on_success():
    dispatched = []
    runner = _cleanup_runner(dispatched)
    runner.start(
        [
            Step("wait_state", state=11, timeout=1.0),
            Step("motor", "trajectory_default", ("a",), cleanup=True),
        ]
    )
    runner.satisfied = lambda step, now: False
    runner.tick(0)
    runner.tick(1.0)
    runner.tick(1.02)
    assert [step.operation for step in dispatched] == ["trajectory_default"]
    assert "timed out" in runner.error

    dispatched.clear()
    runner = _cleanup_runner(dispatched)
    runner.start(
        [
            Step("motor", "state", ("a",), 11),
            Step("motor", "trajectory_default", ("a",), cleanup=True),
        ]
    )
    runner.tick(0)
    runner.tick(0.02)
    assert [step.operation for step in dispatched] == [
        "state",
        "trajectory_default",
    ]
    assert not runner.active and not runner.error


@pytest.mark.parametrize("preempt", ["emergency", "shutdown"])
def test_cleanup_is_carried_after_preempting_script(preempt):
    dispatched = []
    runner = _cleanup_runner(dispatched)
    runner.start(
        [
            Step("motor", "trajectory_cap", ("a",)),
            Step("wait_state", state=11, timeout=60.0),
            Step("motor", "trajectory_default", ("a",), cleanup=True),
        ]
    )
    runner.satisfied = lambda step, now: (
        step.kind == "wait_policy_stopped"
        or (step.kind == "wait_state" and step.state == 1)
    )
    runner.tick(0)
    runner.tick(0.02)
    runner.start(registry()[preempt](("a",)))
    for tick in range(2, 12):
        runner.tick(tick * 0.02)
    operations = [step.operation for step in dispatched]
    assert operations[0] == "trajectory_cap"
    assert operations[-1] == "trajectory_default"
    assert not runner.active and not runner.error


def test_cleanup_failure_surfaces_without_masking_original_error():
    dispatched = []
    runner = _cleanup_runner(
        dispatched, fail_operations=("state", "trajectory_default")
    )
    runner.start(
        [
            Step("motor", "state", ("a",), 11),
            Step("motor", "trajectory_default", ("a",), cleanup=True),
        ]
    )
    runner.tick(0)
    runner.tick(0.02)
    assert not runner.active
    assert runner.error == "state failed; cleanup failed: trajectory_default failed"
