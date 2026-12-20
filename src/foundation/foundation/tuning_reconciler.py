"""Retained tuning decisions, no ROS/CAN; ``BodyControlNode`` applies outputs."""

import math
from collections.abc import Collection, Mapping
from dataclasses import dataclass, field
from typing import overload

from tuning import validate_tuning

SPEED_FIELD = "speed_motor_turns_s"
ACCEL_FIELD = "accel_motor_turns_s2"
TRAJECTORY_FIELDS = (SPEED_FIELD, ACCEL_FIELD)


@dataclass(frozen=True)
class SetTrajectorySpeed:
    """Write one axis trajectory speed limit, in motor turns/s."""

    axis: str
    value: float


@dataclass(frozen=True)
class SetTrajectoryAcceleration:
    """Write one axis trajectory acceleration limit, in motor turns/s^2."""

    axis: str
    value: float


@dataclass(frozen=True)
class RestoreTrajectoryDefault:
    """Restore one axis to its retained profile trajectory limits."""

    axis: str


TuningCommand = (
    SetTrajectorySpeed | SetTrajectoryAcceleration | RestoreTrajectoryDefault
)


@dataclass(frozen=True)
class TuningDecision:
    """Drive writes, parameter-sync values, and startup error for the adapter."""

    commands: tuple[TuningCommand, ...] = ()
    parameter_sync: dict[str, float] = field(default_factory=dict)
    error: str = ""
    error_changed: bool = False
    proposed_tuning: dict[str, float] = field(default_factory=dict)


class TuningReconciler:
    """Retained trajectory tuning/limits state and reconciliation logic."""

    def __init__(
        self,
        actuator_names: Collection[str],
        joint_groups: Mapping[str, Collection[str]],
        initial_limits: Mapping[str, tuple[float, float]],
        ordered_names: Collection[str] | None = None,
    ) -> None:
        """Seed tuning from retained (speed, accel) pairs; groups use -1 if mixed."""
        self.actuator_names = tuple(actuator_names)
        self.ordered_names = tuple(ordered_names or actuator_names)
        self.joint_groups = {group: tuple(axes) for group, axes in joint_groups.items()}
        self.tuning = self._seed_axis_tuning(initial_limits)
        self.tuning.update(self._group_aggregates(self.tuning, include_empty=True))
        self.calibration_capped: set[str] = set()
        self.trajectory_defaults_pushed = False
        self.trajectory_defaults_attempt_at = float("-inf")
        self.trajectory_defaults_error = ""

    def _seed_axis_tuning(
        self, initial_limits: Mapping[str, tuple[float, float]]
    ) -> dict[str, float]:
        tuning: dict[str, float] = {}
        for name in self.actuator_names:
            speed, accel = initial_limits[name]
            tuning[f"{name}.{SPEED_FIELD}"] = float(speed)
            tuning[f"{name}.{ACCEL_FIELD}"] = float(accel)
        return tuning

    def _group_aggregates(
        self, axis_values: Mapping[str, float], *, include_empty: bool = False
    ) -> dict[str, float]:
        aggregates: dict[str, float] = {}
        for group, axes in self.joint_groups.items():
            for field_name in TRAJECTORY_FIELDS:
                values = [
                    axis_values[f"{axis}.{field_name}"]
                    for axis in axes
                    if axis in self.actuator_names
                ]
                if values or include_empty:
                    aggregates[f"{group}.{field_name}"] = (
                        values[0]
                        if values and all(v == values[0] for v in values)
                        else -1.0
                    )
        return aggregates

    def adopt_declared_parameters(self, values: Mapping[str, float]) -> None:
        """Adopt validated launch values; -1 group sentinel is exempt."""
        validate_tuning({
            name: value
            for name, value in values.items()
            if not math.isclose(value, -1.0, rel_tol=0.0, abs_tol=0.0)
        })
        self.tuning = dict(values)

    def operator_update(self, updates: dict[str, float]) -> TuningDecision:
        """Validate whole batch first; commit only after every write succeeds."""
        validate_tuning(updates)
        expanded = self._expand_group_updates(updates)
        return TuningDecision(
            commands=self._trajectory_commands(expanded),
            proposed_tuning={**self.tuning, **updates, **expanded},
        )

    def _expand_group_field(
        self,
        expanded: dict[str, float],
        updates: dict[str, float],
        group: str,
        field_name: str,
        value: float,
    ) -> None:
        for axis in self.joint_groups[group]:
            if axis not in self.actuator_names:
                continue
            axis_key = f"{axis}.{field_name}"
            if axis_key in updates:
                raise ValueError(
                    f"Cannot combine group and per-axis updates for {axis_key}"
                )
            expanded[axis_key] = value

    def _expand_group_updates(self, updates: dict[str, float]) -> dict[str, float]:
        expanded: dict[str, float] = {}
        for key, value in updates.items():
            group, _, field_name = key.rpartition(".")
            if group in self.joint_groups and field_name in TRAJECTORY_FIELDS:
                self._expand_group_field(expanded, updates, group, field_name, value)
            elif group not in self.joint_groups:
                expanded[key] = value
        return expanded

    @staticmethod
    def _trajectory_commands(
        expanded: dict[str, float],
    ) -> tuple[SetTrajectorySpeed | SetTrajectoryAcceleration, ...]:
        commands: list[SetTrajectorySpeed | SetTrajectoryAcceleration] = []
        for key, value in expanded.items():
            axis, _, field_name = key.rpartition(".")
            if field_name == SPEED_FIELD:
                commands.append(SetTrajectorySpeed(axis, value))
            elif field_name == ACCEL_FIELD:
                commands.append(SetTrajectoryAcceleration(axis, value))
        return tuple(commands)

    @overload
    def report_operator_result(
        self, decision: TuningDecision, failed_parameter: str
    ) -> str: ...

    @overload
    def report_operator_result(
        self, decision: TuningDecision, failed_parameter: None = None
    ) -> None: ...

    def report_operator_result(
        self, decision: TuningDecision, failed_parameter: str | None = None
    ) -> str | None:
        """Commit proposed values on success; on failure keep tuning, return reason."""
        if failed_parameter is not None:
            return f"CAN rejected {failed_parameter}; earlier writes may have applied"
        self.tuning = dict(decision.proposed_tuning)
        return None

    def record_synced_parameters(self, updates: dict[str, float]) -> None:
        """Record sync values without writes, so sync never bounces as tuning."""
        self.tuning.update(updates)

    def sync_decision(
        self, retained_limits: Mapping[str, tuple[float, float]]
    ) -> TuningDecision:
        """Return drifted panel values; caps leave retained limits unchanged."""
        authoritative = self._authoritative_parameters(retained_limits)
        changed = {
            name: value
            for name, value in authoritative.items()
            if name in self.tuning and self.tuning[name] != value
        }
        return TuningDecision(parameter_sync=changed)

    def _authoritative_parameters(
        self, retained_limits: Mapping[str, tuple[float, float]]
    ) -> dict[str, float]:
        authoritative: dict[str, float] = {}
        for axis in self.actuator_names:
            speed, accel = retained_limits[axis]
            authoritative[f"{axis}.{SPEED_FIELD}"] = speed
            authoritative[f"{axis}.{ACCEL_FIELD}"] = accel
        authoritative.update(self._group_aggregates(authoritative))
        return authoritative

    def startup_push_decision(
        self, snapshots: Mapping[str, bool], now: float
    ) -> TuningDecision:
        """Plan once-only startup push when ready; 1 Hz, never while capped."""
        if not self._startup_push_due(snapshots, now):
            return TuningDecision()
        self.trajectory_defaults_attempt_at = now
        self.trajectory_defaults_pushed = False
        return TuningDecision(
            commands=tuple(
                RestoreTrajectoryDefault(name) for name in self.ordered_names
            )
        )

    def _startup_push_due(self, snapshots: Mapping[str, bool], now: float) -> bool:
        if self.calibration_capped or self.trajectory_defaults_pushed:
            return False
        if now - self.trajectory_defaults_attempt_at < 1.0:
            return False
        return set(snapshots) == set(self.ordered_names) and all(
            snapshots[name] for name in self.ordered_names
        )

    def report_startup_push_result(self, results: Mapping[str, bool]) -> TuningDecision:
        """Record push outcomes; failures retry and log once per distinct error."""
        failed = [name for name in self.ordered_names if not results[name]]
        if failed:
            message = "Profile trap-traj limits not verified for: " + ", ".join(failed)
            changed = message != self.trajectory_defaults_error
            self.trajectory_defaults_error = message
            return TuningDecision(error=message, error_changed=changed)
        self.trajectory_defaults_pushed = True
        self.trajectory_defaults_error = ""
        return TuningDecision()

    def mark_calibration_capped(self, axis: str) -> None:
        """Mark capped before writing, so partial caps still restore."""
        self.calibration_capped.add(axis)

    def discard_calibration_capped(self, axis: str) -> None:
        """Clear an axis cap record after an explicit profile reset."""
        self.calibration_capped.discard(axis)

    def calibration_restore_decision(self) -> TuningDecision:
        """Plan restoring every capped axis, including after an abort."""
        return TuningDecision(
            commands=tuple(
                RestoreTrajectoryDefault(name)
                for name in sorted(self.calibration_capped)
            )
        )

    def report_calibration_restore_result(
        self, results: Mapping[str, bool]
    ) -> list[str]:
        """Clear restored axes; failed axes stay capped for retry."""
        failed: list[str] = []
        for name in sorted(self.calibration_capped):
            if results[name]:
                self.calibration_capped.discard(name)
            else:
                failed.append(name)
        return failed
