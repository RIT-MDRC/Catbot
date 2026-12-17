"""Retained trajectory-tuning state and reconciliation decisions.

``TuningReconciler`` owns the operator tuning values, the calibration-cap
set, and the startup profile-limit push state. It never touches ROS or
CAN: inputs are plain values supplied by ``BodyControlNode`` and outputs
are explicit ``TuningDecision`` objects naming the drive writes and
parameter-sync values for ``BodyControlNode`` to apply. Keeping the
decisions here lets tests drive retained-state rules without a ROS node.
"""

from dataclasses import dataclass, field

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


@dataclass(frozen=True)
class TuningDecision:
    """Explicit outputs for ``BodyControlNode`` to apply.

    ``commands`` are drive writes in execution order. ``parameter_sync``
    maps ROS parameter names to values the tuning panel should show.
    ``error`` carries startup-push failure state; ``error_changed`` tells
    the adapter whether that error is new and worth logging.
    """

    commands: tuple = ()
    parameter_sync: dict = field(default_factory=dict)
    error: str = ""
    error_changed: bool = False
    # Proposed tuning values, committed only after every operator write
    # succeeds; empty for decisions that do not change tuning values.
    proposed_tuning: dict = field(default_factory=dict)


class TuningReconciler:
    """Retained trajectory tuning/limits state and reconciliation logic."""

    def __init__(
        self, actuator_names, joint_groups, initial_limits, ordered_names=None
    ):
        """Seed tuning values from retained per-axis limits.

        ``initial_limits`` maps each axis to its retained
        ``(speed_motor_turns_s, accel_motor_turns_s2)`` pair. Group
        aggregates are the shared value, or -1 when axes differ.
        """
        self.actuator_names = tuple(actuator_names)
        # Startup writes follow axis-ID order, as before the split.
        self.ordered_names = tuple(ordered_names or actuator_names)
        self.joint_groups = {group: tuple(axes) for group, axes in joint_groups.items()}
        self.tuning = {}
        for name in self.actuator_names:
            speed, accel = initial_limits[name]
            self.tuning[f"{name}.{SPEED_FIELD}"] = float(speed)
            self.tuning[f"{name}.{ACCEL_FIELD}"] = float(accel)
        for group, axes in self.joint_groups.items():
            for field_name in TRAJECTORY_FIELDS:
                values = [
                    self.tuning[f"{axis}.{field_name}"]
                    for axis in axes
                    if axis in self.actuator_names
                ]
                self.tuning[f"{group}.{field_name}"] = (
                    values[0]
                    if values and all(v == values[0] for v in values)
                    else -1.0
                )
        self.calibration_capped = set()
        self.trajectory_defaults_pushed = False
        self.trajectory_defaults_attempt_at = float("-inf")
        self.trajectory_defaults_error = ""

    def adopt_declared_parameters(self, values):
        """Adopt launch-supplied parameter values after validation.

        The -1 group aggregate is the "mixed" sentinel, not an operator
        limit, so it is exempt from the positive-limit validation.
        """
        validate_tuning(
            {name: value for name, value in values.items() if value != -1.0}
        )
        self.tuning = dict(values)

    def operator_update(self, updates):
        """Validate an operator tuning batch and plan its drive writes.

        The whole batch validates before any command is planned, so a
        rejected batch produces no writes. Group updates expand to each
        axis in the group; combining a group update with a per-axis
        update for the same field is rejected. The proposed tuning
        values commit only via :meth:`report_operator_result` after
        every write succeeds.
        """
        validate_tuning(updates)
        expanded = {}
        for key, value in updates.items():
            group, _, field_name = key.rpartition(".")
            if group in self.joint_groups and field_name in TRAJECTORY_FIELDS:
                for axis in self.joint_groups[group]:
                    if axis in self.actuator_names:
                        axis_key = f"{axis}.{field_name}"
                        if axis_key in updates:
                            raise ValueError(
                                f"Cannot combine group and per-axis updates for {axis_key}"
                            )
                        expanded[axis_key] = value
            elif group not in self.joint_groups:
                expanded[key] = value
        commands = []
        for key, value in expanded.items():
            axis, _, field_name = key.rpartition(".")
            if field_name == SPEED_FIELD:
                commands.append(SetTrajectorySpeed(axis, value))
            elif field_name == ACCEL_FIELD:
                commands.append(SetTrajectoryAcceleration(axis, value))
        return TuningDecision(
            commands=tuple(commands),
            proposed_tuning={**self.tuning, **updates, **expanded},
        )

    def report_operator_result(self, decision, failed_parameter=None):
        """Commit proposed tuning values after successful drive writes.

        On failure the tuning values stay unchanged (earlier writes may
        have applied; parameter sync repairs the panel from retained
        limits) and the exact rejection reason is returned.
        """
        if failed_parameter is not None:
            return f"CAN rejected {failed_parameter}; earlier writes may have applied"
        self.tuning = dict(decision.proposed_tuning)
        return None

    def record_synced_parameters(self, updates):
        """Record authoritative parameter-sync values without drive writes.

        Sync values come from retained limits, so recording them must
        never bounce back as an operator tuning request. Group
        aggregates may be the -1 "mixed" sentinel here.
        """
        self.tuning.update(updates)

    def sync_decision(self, retained_limits):
        """Plan parameter-sync values from retained per-axis limits.

        Retained limits are the authoritative record of the last limits
        sent to the drives. Paths that change them without a parameter
        write (startup profile push, calibration restore, explicit
        trajectory_default reset) leave the Foxglove tuning panel
        showing pre-reset values until this sync runs. Group aggregates
        are recomputed (-1 when axes differ), which also repairs a
        group value made stale by a per-axis update. The calibration
        cap deliberately does not change retained limits, so the panel
        keeps showing the operator tuning the restore will re-apply.
        Only values that drifted from the recorded tuning are returned.
        """
        authoritative = {}
        for axis in self.actuator_names:
            speed, accel = retained_limits[axis]
            authoritative[f"{axis}.{SPEED_FIELD}"] = speed
            authoritative[f"{axis}.{ACCEL_FIELD}"] = accel
        for group, axes in self.joint_groups.items():
            for field_name in TRAJECTORY_FIELDS:
                values = [
                    authoritative[f"{axis}.{field_name}"]
                    for axis in axes
                    if axis in self.actuator_names
                ]
                if values:
                    authoritative[f"{group}.{field_name}"] = (
                        values[0] if all(v == values[0] for v in values) else -1.0
                    )
        changed = {
            name: value
            for name, value in authoritative.items()
            if name in self.tuning and self.tuning[name] != value
        }
        return TuningDecision(parameter_sync=changed)

    def startup_push_decision(self, snapshots, now):
        """Decide whether to push profile trajectory limits at startup.

        ``snapshots`` maps each axis name to whether that axis is fresh,
        fault-free, and IDLE or closed-loop (never during calibration
        or homing, where caps are deliberate); ``BodyControlNode``
        computes those flags from motor state. The push happens once,
        throttled to one attempt per second, and never while a
        calibration cap is active. This initial push is the one place
        profile limits apply without an operator request; policy enable
        deliberately does not re-assert them, so operator tuning set
        after startup stays in effect.
        """
        if self.calibration_capped or self.trajectory_defaults_pushed:
            return TuningDecision()
        if now - self.trajectory_defaults_attempt_at < 1.0:
            return TuningDecision()
        if set(snapshots) != set(self.ordered_names) or not all(
            snapshots[name] for name in self.ordered_names
        ):
            return TuningDecision()
        self.trajectory_defaults_attempt_at = now
        self.trajectory_defaults_pushed = False
        return TuningDecision(
            commands=tuple(
                RestoreTrajectoryDefault(name) for name in self.ordered_names
            )
        )

    def report_startup_push_result(self, results):
        """Record startup-push write outcomes for retry/error state.

        ``results`` maps axis name to write success. A failure is
        retried on a later tick, not silently dropped; the returned
        decision carries the error text and whether it changed, so the
        adapter logs each distinct failure once.
        """
        failed = [name for name in self.ordered_names if not results[name]]
        if failed:
            message = "Profile trap-traj limits not verified for: " + ", ".join(failed)
            changed = message != self.trajectory_defaults_error
            self.trajectory_defaults_error = message
            return TuningDecision(error=message, error_changed=changed)
        self.trajectory_defaults_pushed = True
        self.trajectory_defaults_error = ""
        return TuningDecision()

    def mark_calibration_capped(self, axis):
        """Record an axis as calibration-capped before its cap write.

        Marking before the write means a failed or partial cap send
        still restores every axis that may have been configured.
        """
        self.calibration_capped.add(axis)

    def discard_calibration_capped(self, axis):
        """Clear an axis cap record after an explicit profile reset."""
        self.calibration_capped.discard(axis)

    def calibration_restore_decision(self):
        """Plan restoring every capped axis, including after an abort."""
        return TuningDecision(
            commands=tuple(
                RestoreTrajectoryDefault(name)
                for name in sorted(self.calibration_capped)
            )
        )

    def report_calibration_restore_result(self, results):
        """Clear restored axes; return axes whose restore failed.

        ``results`` maps axis name to write success. Failed axes stay
        capped so the next stop/shutdown retries their restore.
        """
        failed = []
        for name in sorted(self.calibration_capped):
            if results[name]:
                self.calibration_capped.discard(name)
            else:
                failed.append(name)
        return failed
