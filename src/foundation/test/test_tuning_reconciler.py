"""TuningReconciler decisions without ROS or CAN hardware."""

import math
import sys
from pathlib import Path

import pytest
from component.actuator import actuator_actions
from foundation.configuration import FOUNDATION_DEFAULTS

FOUNDATION_ROOT_DIR = Path(__file__).resolve().parents[1] / "foundation"
sys.path.insert(0, str(FOUNDATION_ROOT_DIR))

from tuning_reconciler import (
    RestoreTrajectoryDefault,
    SetTrajectoryAcceleration,
    SetTrajectorySpeed,
    TuningReconciler,
)

JOINT_GROUPS = {
    "abduction": ("fla", "fra", "bla", "bra"),
    "flexion": ("flf", "frf", "blf", "brf"),
    "knee": ("flk", "frk", "blk", "brk"),
}
AXES = tuple(axis for axes in JOINT_GROUPS.values() for axis in axes)


def make_reconciler(speed=2.0, accel=3.0, axes=AXES):
    return TuningReconciler(
        axes,
        JOINT_GROUPS,
        dict.fromkeys(axes, (speed, accel)),
        ordered_names=list(axes),
    )


def test_initial_tuning_has_only_trajectory_fields_and_mixed_sentinel():
    reconciler = make_reconciler()
    assert math.isclose(reconciler.tuning["fla.speed_motor_turns_s"], 2.0)
    assert math.isclose(reconciler.tuning["knee.accel_motor_turns_s2"], 3.0)
    assert not any("gain" in name for name in reconciler.tuning)
    mixed = TuningReconciler(
        ("fla", "fra"),
        JOINT_GROUPS,
        {"fla": (2.0, 3.0), "fra": (5.0, 3.0)},
    )
    assert math.isclose(mixed.tuning["abduction.speed_motor_turns_s"], -1.0)
    assert math.isclose(mixed.tuning["abduction.accel_motor_turns_s2"], 3.0)


def test_adopt_declared_parameters_validates_and_exempts_mixed_sentinel():
    reconciler = make_reconciler()
    declared = dict(reconciler.tuning, **{"knee.speed_motor_turns_s": -1.0})
    reconciler.adopt_declared_parameters(declared)
    assert math.isclose(reconciler.tuning["knee.speed_motor_turns_s"], -1.0)
    with pytest.raises(ValueError, match="must be positive"):
        reconciler.adopt_declared_parameters({"fla.speed_motor_turns_s": 0.0})


def test_operator_update_expands_groups_into_explicit_commands():
    reconciler = make_reconciler()
    decision = reconciler.operator_update({
        "flexion.speed_motor_turns_s": 4.0,
        "flk.accel_motor_turns_s2": 5.0,
    })
    assert decision.commands == (
        *(SetTrajectorySpeed(axis, 4.0) for axis in JOINT_GROUPS["flexion"]),
        SetTrajectoryAcceleration("flk", 5.0),
    )
    # Nothing commits until the adapter reports every write succeeded.
    assert math.isclose(reconciler.tuning["flexion.speed_motor_turns_s"], 2.0)
    assert reconciler.report_operator_result(decision) is None
    assert math.isclose(reconciler.tuning["flexion.speed_motor_turns_s"], 4.0)
    assert math.isclose(reconciler.tuning["flf.speed_motor_turns_s"], 4.0)
    assert math.isclose(reconciler.tuning["flk.accel_motor_turns_s2"], 5.0)


def test_operator_update_rejects_whole_batch_before_planning_writes():
    reconciler = make_reconciler()
    with pytest.raises(ValueError, match="must be positive"):
        reconciler.operator_update({
            "fla.speed_motor_turns_s": 4.0,
            "fra.accel_motor_turns_s2": -1.0,
        })
    with pytest.raises(ValueError, match="Cannot combine group and per-axis"):
        reconciler.operator_update({
            "flexion.speed_motor_turns_s": 4.0,
            "flf.speed_motor_turns_s": 2.0,
        })
    assert math.isclose(reconciler.tuning["fla.speed_motor_turns_s"], 2.0)


def test_operator_write_failure_keeps_tuning_and_reports_partial_writes():
    reconciler = make_reconciler()
    decision = reconciler.operator_update({"knee.speed_motor_turns_s": 4.0})
    reason = reconciler.report_operator_result(decision, "frk.speed_motor_turns_s")
    assert reason == (
        "CAN rejected frk.speed_motor_turns_s; earlier writes may have applied"
    )
    assert math.isclose(reconciler.tuning["knee.speed_motor_turns_s"], 2.0)


def test_sync_decision_reports_only_drift_and_recomputes_mixed_group():
    reconciler = make_reconciler()
    retained = dict.fromkeys(AXES, (2.0, 3.0))
    assert reconciler.sync_decision(retained).parameter_sync == {}
    retained["flf"] = (5.0, 3.0)
    decision = reconciler.sync_decision(retained)
    assert decision.parameter_sync == {
        "flf.speed_motor_turns_s": 5.0,
        "flexion.speed_motor_turns_s": -1.0,
    }
    reconciler.record_synced_parameters(decision.parameter_sync)
    assert reconciler.sync_decision(retained).parameter_sync == {}


def test_startup_push_waits_throttles_retries_and_reports_error_once():
    reconciler = make_reconciler(axes=("a", "b"))
    ready = {"a": True, "b": True}
    assert reconciler.startup_push_decision({"a": True}, 10.0).commands == ()
    assert (
        reconciler.startup_push_decision({"a": True, "b": False}, 10.0).commands == ()
    )
    decision = reconciler.startup_push_decision(ready, 10.0)
    assert decision.commands == (
        RestoreTrajectoryDefault("a"),
        RestoreTrajectoryDefault("b"),
    )
    outcome = reconciler.report_startup_push_result({"a": True, "b": False})
    assert outcome.error_changed
    assert "b" in outcome.error
    assert not reconciler.trajectory_defaults_pushed
    # Throttled for one second after the attempt.
    assert reconciler.startup_push_decision(ready, 10.5).commands == ()
    retry = reconciler.startup_push_decision(ready, 11.1)
    assert len(retry.commands) == 2
    outcome = reconciler.report_startup_push_result({"a": True, "b": False})
    assert not outcome.error_changed
    reconciler.startup_push_decision(ready, 12.2)
    outcome = reconciler.report_startup_push_result({"a": True, "b": True})
    assert not outcome.error
    assert reconciler.trajectory_defaults_pushed
    assert reconciler.startup_push_decision(ready, 13.3).commands == ()


def test_startup_push_never_overwrites_calibration_caps():
    reconciler = make_reconciler(axes=("a", "b"))
    reconciler.mark_calibration_capped("a")
    assert reconciler.startup_push_decision({"a": True, "b": True}, 10.0).commands == ()


def test_calibration_restore_clears_successes_and_retries_failures():
    reconciler = make_reconciler(axes=("a", "b"))
    reconciler.mark_calibration_capped("b")
    reconciler.mark_calibration_capped("a")
    decision = reconciler.calibration_restore_decision()
    assert decision.commands == (
        RestoreTrajectoryDefault("a"),
        RestoreTrajectoryDefault("b"),
    )
    failed = reconciler.report_calibration_restore_result({"a": False, "b": True})
    assert failed == ["a"]
    assert reconciler.calibration_capped == {"a"}
    reconciler.discard_calibration_capped("a")
    assert reconciler.calibration_restore_decision().commands == ()


def test_gain_tuning_surface_is_absent_but_low_level_api_remains():

    assert "gain_update_period_seconds" not in FOUNDATION_DEFAULTS
    assert "gain_scale_step" not in FOUNDATION_DEFAULTS
    main_source = (FOUNDATION_ROOT_DIR / "main.py").read_text()
    for removed in (
        "policy_gain_scale",
        "gain_scale",
        "position_gain",
        "velocity_gain",
        "integrator_gain",
        "_apply_gains",
    ):
        assert removed not in main_source
    # The low-level drive API stays for direct callers.

    assert callable(actuator_actions.set_controller_gains)
