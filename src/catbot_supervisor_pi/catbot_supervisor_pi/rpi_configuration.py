"""Pi operational limits, separate from Orin settings and hardware protocol data."""

from dataclasses import Field, dataclass, fields, replace
from typing import TYPE_CHECKING, cast

if TYPE_CHECKING:
    from catbot_supervisor_pi.step import StepInterface

from catbot_supervisor.core import Limits

from catbot_description import BODY_TIMEOUT_SECONDS, validate_positive


@dataclass(frozen=True)
class OperationalSettings:
    tick_period_seconds: float = 0.02
    probe_period_seconds: float = 0.1
    health_period_seconds: float = 1.0
    recovery_timeout_seconds: float = 3.0
    emergency_retry_seconds: float = 1.0
    remote_stop_retry_seconds: float = 1.0
    compute_warning_interval_seconds: float = 30.0
    shutdown_timeout_seconds: float = 3.0
    position_tolerance_degrees: float = 1.0
    velocity_tolerance_degrees_s: float = 1.0
    script_step_timeout_seconds: float = 3.0
    clear_errors_timeout_seconds: float = 3.0
    state_transition_timeout_seconds: float = 3.0
    arm_timeout_seconds: float = 3.0
    zero_ready_timeout_seconds: float = 5.0
    position_move_timeout_seconds: float = 15.0
    homing_timeout_seconds: float = 30.0
    calibration_timeout_seconds: float = 60.0
    operator_timeout_seconds: float = 120.0
    homing_delay_seconds: float = 15.0
    policy_startup_timeout_seconds: float = 120.0
    # Per-stage budgets inside the overall policy startup deadline:
    # link convergence on a cold boot (chrony, discovery, preflight)
    # is the slow stage; job acceptance includes the Orin-side refusal
    # wait and bundle load, so it stays generous.
    policy_link_timeout_seconds: float = 60.0
    policy_job_timeout_seconds: float = 30.0
    policy_stop_timeout_seconds: float = 8.0
    health_wait_timeout_seconds: float = 5.0
    job_restart_timeout_seconds: float = 8.0
    front_flexion_clearance_degrees: float = 30.0
    calibration_speed_cap_motor_turns_s: float = 10.0
    policy_enable_blend_seconds: float = 0.5
    calibration_accel_cap_motor_turns_s2: float = 20.0
    manual_move_timeout_seconds: float = 15.0
    manual_limits_timeout_seconds: float = 3.0

    def __post_init__(self) -> None:
        validate_positive(vars(self))

    def apply_timeout(self, step: "StepInterface") -> "StepInterface":
        """Apply the named timeout_policy budget to a built-in script step."""
        return replace(
            step,
            timeout=getattr(self, cast("str", step.timeout_policy)),
        )


def _float_default(field: Field[object]) -> float:
    if not isinstance(field.default, float):
        raise TypeError(f"OperationalSettings.{field.name} default must be float")
    return field.default


OPERATIONAL_DEFAULTS: dict[str, float] = {
    field.name: _float_default(field) for field in fields(OperationalSettings)
}
RPI_DEFAULTS = {
    **vars(Limits()),
    **OPERATIONAL_DEFAULTS,
    "body_timeout": BODY_TIMEOUT_SECONDS,
    "min_cpu_headroom_percent": 10.0,
    "max_temperature_c": 80.0,
    "heartbeat_recovery_seconds": 1.0,
    "freshness_latch_seconds": 1.0,
    "controller_reconnect_timeout": 10.0,
    "manual_drag_timeout": 0.5,
}
