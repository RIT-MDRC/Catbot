"""Foundation service validation and immediate I/O, without ROS or CAN hardware."""

import importlib.util
import json
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, call

import pytest


@pytest.fixture
def body_io(monkeypatch):
    root = Path(__file__).parents[1] / "foundation"
    monkeypatch.syspath_prepend(str(root))
    modules = {
        "std_msgs.msg": {"String": SimpleNamespace},
        "rclpy": {},
        "rcl_interfaces.msg": {
            "ParameterDescriptor": SimpleNamespace,
            "SetParametersResult": SimpleNamespace,
        },
        "rclpy.node": {"Node": object},
        "rclpy.parameter": {
            "Parameter": lambda name, value=None: SimpleNamespace(
                name=name, value=value
            )
        },
        "rclpy.executors": {
            "ExternalShutdownException": type(
                "ExternalShutdownException", (Exception,), {}
            )
        },
        "rclpy.signals": {"SignalHandlerOptions": SimpleNamespace(NO=0)},
        "rclpy.qos": dict.fromkeys(
            ("DurabilityPolicy", "HistoryPolicy", "QoSProfile", "ReliabilityPolicy"),
            object,
        ),
        "catbot_interfaces.msg": dict.fromkeys(
            (
                "ActuatorErrorState",
                "ActuatorKinematicState",
                "ActuatorPositionCommand",
                "BodyErrorState",
                "BodyKinematicState",
            ),
            object,
        ),
        "catbot_interfaces.srv": {"MotorCommand": object, "RebootControllers": object},
    }
    for name, attrs in modules.items():
        module = ModuleType(name)
        module.__dict__.update(attrs)
        monkeypatch.setitem(sys.modules, name, module)
    spec = importlib.util.spec_from_file_location(
        "body_io_under_test", root / "main.py"
    )
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    snapshots = {
        name: SimpleNamespace(
            axis_id=axis_id,
            current_state=module.MotorState.IDLE,
            axis_error=0,
            last_heartbeat_time=10.0,
            current_position=0.0,
            current_velocity=0.0,
            last_encoder_estimate_time=10.0,
        )
        for axis_id, name in enumerate(("a", "b"))
    }
    monkeypatch.setattr(module.time, "monotonic", lambda: 10.1)
    monkeypatch.setattr(
        module.motor_actions, "get_state_snapshot", snapshots.__getitem__
    )
    for owner, name in (
        (module.motor_actions, "set_axis_state"),
        (module.motor_actions, "set_encoder_log_period"),
        (module.motor_actions, "clear_error_message"),
        (module.motor_actions, "hold_current_position"),
        (module.motor_actions, "hold_after_fault"),
        (module.actuator_actions, "configure_trajectory"),
        (module.actuator_actions, "configure_trajectory_default"),
    ):
        monkeypatch.setattr(owner, name, Mock(return_value=True))
    node = SimpleNamespace(
        actuator_names=("a", "b"),
        ordered_motor_names=["a", "b"],
        motion_inhibited=False,
        emergency_disarm=False,
        invalid_kinematics=set(),
        calibration_capped=set(),
        heartbeat_timeout_seconds=0.4,
        encoder_timeout_seconds=0.2,
        error_request_period_seconds=1.0,
        gain_scale_step=0.05,
    )
    restore_limits = module.BodyControlNode._restore_calibration_limits
    node._restore_calibration_limits = lambda: restore_limits(node)
    node._ready_motor_names = lambda **kwargs: (
        module.BodyControlNode._ready_motor_names(node, **kwargs)
    )
    node._motor_ready = lambda *args, **kwargs: module.BodyControlNode._motor_ready(
        node, *args, **kwargs
    )
    logger = SimpleNamespace(error=Mock(), info=Mock(), warning=Mock())
    node.get_logger = lambda: logger
    monkeypatch.setattr(module, "kinematic_values", Mock(return_value=(True, 0.0, 0.0)))
    monkeypatch.setattr(
        module.actuator_actions, "validate_target_position", Mock(return_value=0.0)
    )
    monkeypatch.setattr(
        module.actuator_actions, "set_target_position", Mock(return_value=True)
    )
    return module, node, snapshots


def test_limits_topic_reports_each_active_profile(body_io, monkeypatch):
    module, node, _ = body_io
    values = {"a": (-27.0, 41.0), "b": (-55.0, 55.0)}
    monkeypatch.setattr(
        module.actuator_actions, "get_logical_position_limits", values.__getitem__
    )
    node.limits_publisher = SimpleNamespace(publish=Mock())
    module.BodyControlNode._publish_limits(node)
    assert json.loads(node.limits_publisher.publish.call_args.args[0].data) == {
        "a": [-27.0, 41.0],
        "b": [-55.0, 55.0],
    }


def test_unconvertible_feedback_blocks_position_control_without_motor_writes(body_io):
    module, node, snapshots = body_io
    for motor in snapshots.values():
        motor.current_state = module.MotorState.CLOSED_LOOP_CONTROL
    module.kinematic_values.side_effect = lambda name, *_, **__: (
        (False, float("nan"), float("nan")) if name == "b" else (True, 0.0, 0.0)
    )
    assert node._ready_motor_names() == {"a"}
    module.BodyControlNode._position_callback(
        node, SimpleNamespace(actuator_names=["b"], positions_degrees=[0.0])
    )
    module.actuator_actions.set_target_position.assert_not_called()
    module.motor_actions.set_axis_state.assert_not_called()


def test_ready_check_samples_clock_after_each_motor_snapshot(body_io, monkeypatch):
    module, node, snapshots = body_io
    clock = [10.1]
    monkeypatch.setattr(module.time, "monotonic", lambda: clock[0])

    def receive_before_snapshot(name):
        clock[0] += 0.001
        motor = snapshots[name]
        motor.current_state = module.MotorState.CLOSED_LOOP_CONTROL
        motor.last_encoder_estimate_time = clock[0]
        return motor

    monkeypatch.setattr(
        module.motor_actions, "get_state_snapshot", receive_before_snapshot
    )
    assert node._ready_motor_names() == {"a", "b"}
    module.motor_actions.set_axis_state.assert_not_called()


def test_error_publisher_uses_one_snapshot_for_readiness_and_reported_state(
    body_io, monkeypatch
):
    module, node, snapshots = body_io
    clock = [10.1]
    monkeypatch.setattr(module.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(module, "BodyErrorState", lambda: SimpleNamespace(actuators=[]))
    monkeypatch.setattr(module, "ActuatorErrorState", SimpleNamespace)
    node.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=lambda: "stamp")
    )
    node.error_state_publisher = Mock()
    node.last_error_request_times = {}

    def receive_before_snapshot(name):
        clock[0] += 0.001
        motor = snapshots[name]
        motor.current_state = module.MotorState.CLOSED_LOOP_CONTROL
        motor.last_encoder_estimate_time = clock[0]
        for category in ("motor", "encoder", "sensorless", "controller"):
            setattr(motor, f"{category}_error", 0)
            setattr(motor, f"{category}_error_flag", False)
        return motor

    reader = Mock(side_effect=receive_before_snapshot)
    monkeypatch.setattr(module.motor_actions, "get_state_snapshot", reader)
    module.BodyControlNode._update_error_state(node)
    states = node.error_state_publisher.publish.call_args.args[0].actuators
    assert [(s.actuator_name, s.ready, s.axis_state) for s in states] == [
        ("a", True, 8),
        ("b", True, 8),
    ]
    assert reader.call_args_list == [call("a"), call("b")]
    assert [
        c.kwargs["motor_state"] for c in module.kinematic_values.call_args_list
    ] == [
        snapshots["a"],
        snapshots["b"],
    ]


@pytest.mark.parametrize(
    "field,value",
    [
        ("last_encoder_estimate_time", 9.0),
        ("last_heartbeat_time", 9.0),
        ("current_position", float("nan")),
        ("current_velocity", float("inf")),
        ("axis_error", 8192),
        ("motor_error_flag", True),
    ],
)
def test_readiness_still_rejects_stale_invalid_or_faulted_feedback(
    body_io, field, value
):
    module, node, snapshots = body_io
    for motor in snapshots.values():
        motor.current_state = module.MotorState.CLOSED_LOOP_CONTROL
    setattr(snapshots["b"], field, value)
    assert node._ready_motor_names() == {"a"}
    module.motor_actions.set_axis_state.assert_not_called()


def test_position_publisher_keeps_roster_and_logs_conversion_failure_once(
    body_io, monkeypatch
):
    import math

    module, node, _ = body_io
    monkeypatch.setattr(
        module, "BodyKinematicState", lambda: SimpleNamespace(actuators=[])
    )
    monkeypatch.setattr(module, "ActuatorKinematicState", SimpleNamespace)
    node.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=lambda: "stamp")
    )
    node.position_state_publisher = Mock()
    module.kinematic_values.side_effect = lambda name, *_, **__: (
        (False, math.nan, math.nan) if name == "b" else (True, 12.0, 3.0)
    )
    for _ in range(2):
        module.BodyControlNode._publish_position_state(node)
    message = node.position_state_publisher.publish.call_args.args[0]
    assert [a.actuator_name for a in message.actuators] == ["a", "b"]
    assert message.actuators[0].valid and message.actuators[0].position_degrees == 12.0
    assert not message.actuators[1].valid and math.isnan(
        message.actuators[1].position_degrees
    )
    assert math.isnan(message.actuators[1].velocity_degrees_per_second)
    node.get_logger().error.assert_called_once()
    assert '"b"' in node.get_logger().error.call_args.args[0]
    module.kinematic_values.side_effect = None
    module.kinematic_values.return_value = (True, 0.0, 0.0)
    module.BodyControlNode._publish_position_state(node)
    assert all(
        a.valid
        for a in node.position_state_publisher.publish.call_args.args[0].actuators
    )


def command(body_io, operation, names=(), state=0, value=0.0, accel_value=0.0):
    module, node, _ = body_io
    return module.BodyControlNode._motor_command(
        node,
        SimpleNamespace(
            operation=operation,
            actuator_names=names,
            state=state,
            value=value,
            accel_value=accel_value,
        ),
        SimpleNamespace(),
    )


@pytest.mark.parametrize(
    "fault",
    ["unknown", "duplicate", "operation", "state", "heartbeat", "axis", "encoder"],
)
def test_invalid_batch_sends_no_motor_commands(body_io, fault):
    module, _, snapshots = body_io
    operation, names, state = "state", ["a", "b"], 8
    if fault == "unknown":
        names[1] = "missing"
    elif fault == "duplicate":
        names[1] = "a"
    elif fault == "operation":
        operation = "startup"
    elif fault == "state":
        state = 2
    elif fault == "heartbeat":
        snapshots["b"].last_heartbeat_time = 0
    elif fault == "axis":
        snapshots["b"].axis_error = 1
    else:
        snapshots["b"].last_encoder_estimate_time = 0.0
    response = command(body_io, operation, names, state)
    assert not response.success
    module.motor_actions.set_axis_state.assert_not_called()
    module.motor_actions.hold_current_position.assert_not_called()
    module.motor_actions.clear_error_message.assert_not_called()
    module.actuator_actions.configure_trajectory.assert_not_called()


@pytest.mark.parametrize(
    "operation,state,action",
    [
        ("state", 4, "set_axis_state"),
        ("hold", 0, "hold_current_position"),
        ("trajectory", 0, "configure_trajectory"),
        ("clear_errors", 0, "clear_error_message"),
    ],
)
def test_valid_sparse_command_routes_only_to_requested_actuator(
    body_io, operation, state, action
):
    module, _, _ = body_io
    response = command(body_io, operation, ["b"], state)
    assert response.success
    actions = {
        "set_axis_state": module.motor_actions.set_axis_state,
        "hold_current_position": module.motor_actions.hold_current_position,
        "configure_trajectory": module.actuator_actions.configure_trajectory,
        "clear_error_message": module.motor_actions.clear_error_message,
    }
    for name, send in actions.items():
        if name != action:
            send.assert_not_called()
        elif operation == "state":
            send.assert_called_once_with("b", module.MotorState.MOTOR_CALIBRATION)
        else:
            send.assert_called_once_with("b")


def test_trajectory_cap_and_default_route_to_requested_actuator(body_io, monkeypatch):
    module, _, _ = body_io
    capped = Mock(return_value=True)
    default = Mock(return_value=True)
    monkeypatch.setattr(module.actuator_actions, "configure_trajectory_capped", capped)
    monkeypatch.setattr(
        module.actuator_actions, "configure_trajectory_default", default
    )
    assert command(body_io, "trajectory_cap", ["b"], value=10.0).success
    capped.assert_called_once_with("b", 10.0, 0.0)
    default.assert_not_called()
    assert command(
        body_io, "trajectory_cap", ["b"], value=10.0, accel_value=20.0
    ).success
    capped.assert_called_with("b", 10.0, 20.0)
    assert command(body_io, "trajectory_default", ["b"]).success
    default.assert_called_once_with("b")
    assert not command(body_io, "trajectory_cap", ["b"], value=0.0).success
    assert not command(
        body_io, "trajectory_cap", ["b"], value=10.0, accel_value=-1.0
    ).success
    assert capped.call_count == 2


def test_idle_attempts_complete_roster_even_when_unresponsive_or_faulted(body_io):
    module, _, snapshots = body_io
    snapshots["a"].axis_error = 1
    snapshots["b"].last_heartbeat_time = None
    assert command(body_io, "idle").success
    assert module.motor_actions.set_axis_state.call_args_list == [
        call("a", module.MotorState.IDLE),
        call("b", module.MotorState.IDLE),
    ]
    module.motor_actions.clear_error_message.assert_not_called()


def test_send_failures_are_reported_without_any_followup_sequence(body_io):
    module, _, _ = body_io
    module.motor_actions.set_axis_state.side_effect = [True, False]
    response = command(body_io, "state", state=4)
    assert not response.success and "b" in response.message
    assert module.motor_actions.set_axis_state.call_count == 2
    module.motor_actions.hold_current_position.assert_not_called()
    module.actuator_actions.configure_trajectory.assert_not_called()


def test_explicit_move_allows_idle_axes_but_policy_stream_cannot_auto_arm(body_io):
    module, node, _ = body_io
    move = SimpleNamespace(actuator_names=["a"], positions_degrees=[10.0])
    module.BodyControlNode._position_callback(node, move)
    module.actuator_actions.set_target_position.assert_not_called()
    module.BodyControlNode._position_callback(node, move, auto_arm=True)
    module.actuator_actions.set_target_position.assert_called_once_with(
        "a", 10.0, auto_arm=True
    )
    module.actuator_actions.configure_trajectory.assert_not_called()
    module.motor_actions.hold_current_position.assert_not_called()


@pytest.mark.parametrize(
    "invalid", ["bounds", "heartbeat", "encoder", "busy", "axis", "nan"]
)
def test_explicit_move_validates_the_whole_batch_before_any_io(body_io, invalid):
    module, node, states = body_io
    values = [1.0, 2.0]
    if invalid == "bounds":
        module.actuator_actions.validate_target_position.side_effect = [
            1.0,
            ValueError("bounds"),
        ]
    elif invalid == "heartbeat":
        states["b"].last_heartbeat_time = 0.0
    elif invalid == "encoder":
        states["b"].last_encoder_estimate_time = 0.0
    elif invalid == "busy":
        states["b"].current_state = module.MotorState.HOMING
    elif invalid == "axis":
        states["b"].axis_error = 1
    else:
        values[1] = float("nan")
    module.BodyControlNode._position_callback(
        node,
        SimpleNamespace(actuator_names=["a", "b"], positions_degrees=values),
        auto_arm=True,
    )
    module.actuator_actions.set_target_position.assert_not_called()
    module.motor_actions.set_axis_state.assert_not_called()


def test_emergency_latch_blocks_queued_moves_and_arm_until_idle_recovery(body_io):
    module, node, states = body_io
    assert command(body_io, "emergency").success
    assert node.motion_inhibited
    for state in (8, 11, 3):
        assert not command(body_io, "state", state=state).success
    move = SimpleNamespace(actuator_names=["a"], positions_degrees=[10.0])
    module.BodyControlNode._position_callback(node, move, auto_arm=True)
    module.actuator_actions.set_target_position.assert_not_called()
    assert command(body_io, "clear_errors").success
    assert node.motion_inhibited
    states["b"].current_state = module.MotorState.CLOSED_LOOP_CONTROL
    assert not command(body_io, "recover").success
    assert node.motion_inhibited
    states["b"].current_state = module.MotorState.IDLE
    states["b"].last_heartbeat_time = 0.0
    assert not command(body_io, "recover").success
    assert node.motion_inhibited
    states["b"].last_heartbeat_time = 10.0
    assert command(body_io, "recover").success
    assert not node.motion_inhibited
    # Recovery never arms; a new explicit move is still needed.
    assert all(
        call.args[1] == module.MotorState.IDLE
        for call in module.motor_actions.set_axis_state.call_args_list
    )
    module.BodyControlNode._position_callback(node, move, auto_arm=True)
    module.actuator_actions.set_target_position.assert_called_once()


@pytest.mark.parametrize("operation", ["emergency", "fault_stop", "recover"])
def test_partial_emergency_or_recovery_cannot_change_the_global_latch(
    body_io, operation
):
    module, node, _ = body_io
    assert not command(body_io, operation, names=["a"]).success
    assert not node.motion_inhibited
    node.motion_inhibited = True
    assert not command(body_io, "recover", names=["a"]).success
    assert node.motion_inhibited
    module.motor_actions.set_axis_state.assert_not_called()


@pytest.mark.parametrize(
    "problem", ["fault", "heartbeat", "encoder", "homing", "calibrating"]
)
def test_actuator_fault_stop_preserves_healthy_closed_loop_and_blocks_motion(
    body_io, problem
):
    module, node, states = body_io
    for motor in states.values():
        motor.current_state = module.MotorState.CLOSED_LOOP_CONTROL
    if problem == "fault":
        states["b"].encoder_error = 256
    elif problem == "heartbeat":
        states["b"].last_heartbeat_time = 0.0
    elif problem == "encoder":
        states["b"].last_encoder_estimate_time = 0.0
    else:
        states["b"].current_state = (
            module.MotorState.HOMING
            if problem == "homing"
            else module.MotorState.FULL_CALIBRATION_SEQUENCE
        )
    assert command(body_io, "fault_stop").success
    assert node.motion_inhibited
    module.motor_actions.hold_after_fault.assert_called_once_with("a")
    module.motor_actions.set_axis_state.assert_called_once_with(
        "b", module.MotorState.IDLE
    )
    assert not command(body_io, "state", ["a"], 8).success
    module.BodyControlNode._position_callback(
        node,
        SimpleNamespace(actuator_names=["a"], positions_degrees=[10.0]),
        auto_arm=True,
    )
    module.actuator_actions.set_target_position.assert_not_called()


def test_fault_recovery_keeps_healthy_axes_armed_and_requires_fault_clear(body_io):
    module, node, states = body_io
    states["a"].current_state = module.MotorState.CLOSED_LOOP_CONTROL
    states["b"].encoder_error = 256
    assert command(body_io, "fault_stop").success
    assert not command(body_io, "recover").success
    assert node.motion_inhibited
    states["b"].encoder_error = 0
    module.motor_actions.set_axis_state.reset_mock()
    module.motor_actions.hold_after_fault.reset_mock()
    assert command(body_io, "recover").success
    assert not node.motion_inhibited
    module.motor_actions.set_axis_state.assert_not_called()
    module.motor_actions.hold_after_fault.assert_not_called()


def test_failed_hold_idles_only_affected_axis_and_attempts_other_holds(body_io):
    module, _, states = body_io
    for motor in states.values():
        motor.current_state = module.MotorState.CLOSED_LOOP_CONTROL
    module.motor_actions.hold_after_fault.side_effect = [False, True]
    result = command(body_io, "fault_stop")
    assert not result.success and "a" in result.message
    assert module.motor_actions.hold_after_fault.call_args_list == [
        call("a"),
        call("b"),
    ]
    module.motor_actions.set_axis_state.assert_called_once_with(
        "a", module.MotorState.IDLE
    )


def test_explicit_estop_overrides_fault_stop_and_cannot_be_downgraded(body_io):
    module, node, states = body_io
    states["a"].current_state = module.MotorState.CLOSED_LOOP_CONTROL
    assert command(body_io, "fault_stop").success
    assert command(body_io, "emergency").success
    module.motor_actions.set_axis_state.reset_mock()
    module.motor_actions.hold_after_fault.reset_mock()
    assert command(body_io, "fault_stop").success
    assert node.emergency_disarm
    module.motor_actions.hold_after_fault.assert_not_called()
    assert module.motor_actions.set_axis_state.call_args_list == [
        call("a", module.MotorState.IDLE),
        call("b", module.MotorState.IDLE),
    ]
    assert not command(body_io, "recover").success


def test_failed_explicit_move_disarms_the_selected_batch(body_io):
    module, node, _ = body_io
    module.actuator_actions.set_target_position.side_effect = [True, False]
    module.BodyControlNode._position_callback(
        node,
        SimpleNamespace(actuator_names=["a", "b"], positions_degrees=[1.0, 2.0]),
        auto_arm=True,
    )
    assert module.motor_actions.set_axis_state.call_args_list == [
        call("a", module.MotorState.IDLE),
        call("b", module.MotorState.IDLE),
    ]


@pytest.mark.parametrize("exit_kind", ["SIGINT", "SIGTERM", "external_shutdown"])
def test_main_disarms_and_closes_can_before_context_shutdown(
    body_io, monkeypatch, exit_kind
):
    module, node, _ = body_io
    body_type = module.BodyControlNode
    events = []
    context = {"ok": True}
    node.destroy_node = lambda: events.append("destroy")
    node.shutdown_hardware = lambda: body_type.shutdown_hardware(node)
    monkeypatch.setattr(module, "BodyControlNode", lambda: node)
    monkeypatch.setattr(
        module.motor_actions,
        "set_axis_state",
        lambda name, state: events.append(("idle", name, state, context["ok"])),
    )
    monkeypatch.setattr(module.can_actions, "get_names", lambda: ("can0",))
    monkeypatch.setattr(
        module.can_actions, "close", lambda name: events.append(("close", name))
    )
    monkeypatch.setattr(module.rclpy, "init", Mock(), raising=False)

    def spin(_):
        if exit_kind == "external_shutdown":
            context["ok"] = False
            raise module.ExternalShutdownException()
        module.signal.raise_signal(getattr(module.signal, exit_kind))

    def shutdown():
        assert events[-1] == "destroy"
        events.append("context_shutdown")
        context["ok"] = False

    monkeypatch.setattr(module.rclpy, "spin", spin, raising=False)
    monkeypatch.setattr(module.rclpy, "try_shutdown", shutdown, raising=False)
    previous = {
        sig: module.signal.getsignal(sig)
        for sig in (module.signal.SIGINT, module.signal.SIGTERM)
    }
    module.main()
    was_live = exit_kind != "external_shutdown"
    assert events == [
        ("idle", "a", module.MotorState.IDLE, was_live),
        ("idle", "b", module.MotorState.IDLE, was_live),
        ("close", "can0"),
        "destroy",
        "context_shutdown",
    ]
    assert {sig: module.signal.getsignal(sig) for sig in previous} == previous
    module.rclpy.init.assert_called_once_with(
        args=None, signal_handler_options=module.SignalHandlerOptions.NO
    )


def test_tuning_validates_whole_batch_before_can_and_ramps_gains(body_io, monkeypatch):
    module, node = body_io[:2]
    node.get_logger = lambda: Mock()
    node.tuning = {
        "policy_gain_scale": 0.1,
        "a.speed_motor_turns_s": 1.0,
        "a.accel_motor_turns_s2": 1.0,
        "a.position_gain": 20.0,
        "a.velocity_gain": 0.2,
        "a.integrator_gain": 0.3,
    }
    node.actuator_names = ("a",)
    speed = Mock(return_value=True)
    gains = Mock(return_value=True)
    monkeypatch.setattr(module.actuator_actions, "set_trajectory_speed", speed)
    monkeypatch.setattr(module.actuator_actions, "set_controller_gains", gains)
    bad = [
        SimpleNamespace(name="a.speed_motor_turns_s", value=2.0),
        SimpleNamespace(name="policy_gain_scale", value=4.0),
    ]
    assert not module.BodyControlNode._tune(node, bad).successful
    speed.assert_not_called()
    assert module.BodyControlNode._tune(
        node, [SimpleNamespace(name="policy_gain_scale", value=0.5)]
    ).successful
    node.applied_gain_scale = 0.1
    module.BodyControlNode._apply_gains(node)
    assert node.applied_gain_scale == pytest.approx(0.15)
    assert gains.call_args.args[1:] == pytest.approx((3.0, 0.03, 0.045))


def test_joint_group_tuning_validates_and_updates_only_selected_axes(
    body_io, monkeypatch
):
    module, node = body_io[:2]
    node.get_logger = lambda: Mock()
    node.actuator_names = tuple(
        axis for axes in module.JOINT_GROUPS.values() for axis in axes
    )
    node.tuning = {"policy_gain_scale": 1.0}
    for group, axes in module.JOINT_GROUPS.items():
        node.tuning[f"{group}.speed_motor_turns_s"] = 2.0
        node.tuning[f"{group}.accel_motor_turns_s2"] = 3.0
        node.tuning[f"{group}.gain_scale"] = 1.0
        for gain in ("position", "velocity", "integrator"):
            node.tuning[f"{group}.{gain}_gain"] = -1.0
        for axis in axes:
            node.tuning[f"{axis}.speed_motor_turns_s"] = 2.0
            node.tuning[f"{axis}.accel_motor_turns_s2"] = 3.0
            for gain, value in (
                ("position", 20.0),
                ("velocity", 0.2),
                ("integrator", 0.3),
            ):
                node.tuning[f"{axis}.{gain}_gain"] = value
    speed = Mock(return_value=True)
    acceleration = Mock(return_value=True)
    gains = Mock(return_value=True)
    monkeypatch.setattr(module.actuator_actions, "set_trajectory_speed", speed)
    monkeypatch.setattr(
        module.actuator_actions, "set_trajectory_acceleration", acceleration
    )
    monkeypatch.setattr(module.actuator_actions, "set_controller_gains", gains)
    params = [
        SimpleNamespace(name="flexion.speed_motor_turns_s", value=4.0),
        SimpleNamespace(name="knee.accel_motor_turns_s2", value=5.0),
        SimpleNamespace(name="abduction.gain_scale", value=0.5),
    ]
    assert module.BodyControlNode._tune(node, params).successful
    assert {call.args[0] for call in speed.call_args_list} == set(
        module.JOINT_GROUPS["flexion"]
    )
    assert {call.args[0] for call in acceleration.call_args_list} == set(
        module.JOINT_GROUPS["knee"]
    )
    node.applied_gain_scale = 1.0
    node.applied_group_scales = {group: 1.0 for group in module.JOINT_GROUPS}
    module.BodyControlNode._apply_gains(node)
    assert node.applied_group_scales["abduction"] == pytest.approx(0.95)
    assert node.applied_group_scales["knee"] == 1.0
    assert gains.call_count == 12
    speed.reset_mock()
    assert not module.BodyControlNode._tune(
        node,
        [
            SimpleNamespace(name="flexion.speed_motor_turns_s", value=4.0),
            SimpleNamespace(name="flf.speed_motor_turns_s", value=2.0),
        ],
    ).successful
    speed.assert_not_called()
    node.tuning["fla.position_gain"] = -1.0
    assert not module.BodyControlNode._tune(
        node, [SimpleNamespace(name="abduction.gain_scale", value=0.4)]
    ).successful


def test_group_speed_failure_reports_partial_can_writes(body_io, monkeypatch):
    module, node = body_io[:2]
    node.get_logger = lambda: Mock()
    node.actuator_names = module.JOINT_GROUPS["knee"]
    node.tuning = {"knee.speed_motor_turns_s": 2.0}
    send = Mock(side_effect=[True, False])
    monkeypatch.setattr(module.actuator_actions, "set_trajectory_speed", send)
    result = module.BodyControlNode._tune(
        node, [SimpleNamespace(name="knee.speed_motor_turns_s", value=3.0)]
    )
    assert not result.successful
    assert "earlier writes may have applied" in result.reason
    assert node.tuning["knee.speed_motor_turns_s"] == 2.0
    assert send.call_count == 2


def test_group_gain_baselines_enable_group_scale_in_one_batch(body_io):
    module, node = body_io[:2]
    node.get_logger = lambda: Mock()
    node.actuator_names = module.JOINT_GROUPS["flexion"]
    node.tuning = {"flexion.gain_scale": 1.0}
    for gain in ("position", "velocity", "integrator"):
        node.tuning[f"flexion.{gain}_gain"] = -1.0
        for axis in node.actuator_names:
            node.tuning[f"{axis}.{gain}_gain"] = -1.0
    params = [
        SimpleNamespace(name=f"flexion.{gain}_gain", value=value)
        for gain, value in (("position", 20.0), ("velocity", 0.2), ("integrator", 0.3))
    ]
    params.append(SimpleNamespace(name="flexion.gain_scale", value=0.5))
    assert module.BodyControlNode._tune(node, params).successful
    assert all(
        node.tuning[f"{axis}.position_gain"] == 20.0 for axis in node.actuator_names
    )


def test_reboot_checks_disarm_and_attempts_each_selected_board(body_io, monkeypatch):
    module, node, axes = body_io
    for i in range(2, 12):
        axes[str(i)] = SimpleNamespace(**{**vars(axes["a"]), "axis_id": i})
    node.ordered_motor_names = list(axes)
    send = Mock(side_effect=[False, True])
    monkeypatch.setattr(module.motor_actions, "reboot", send)
    request = SimpleNamespace(actuator_names=["a", "b", "3"], all_controllers=False)
    response = SimpleNamespace(sent_boards=[], success=False)
    axes["3"].current_state = module.MotorState.CLOSED_LOOP_CONTROL
    reboot = module.BodyControlNode._reboot_controllers
    reboot(node, request, response)
    send.assert_not_called()
    axes["3"].current_state = module.MotorState.IDLE
    reboot(node, request, response)
    assert send.call_args_list == [call("a"), call("2")]
    assert response.sent_boards == [2] and not response.success
    assert node.motion_inhibited and node.emergency_disarm


def test_node_configuration_reaches_every_motor_and_readiness(body_io, monkeypatch):
    module, node, snapshots = body_io
    values = {"heartbeat_timeout_seconds": 1.0, "encoder_timeout_seconds": 0.4}
    node.declare_parameter = lambda name, default, descriptor: SimpleNamespace(
        value=values.get(name, default)
    )
    configure = Mock()
    monkeypatch.setattr(module.motor_actions, "set_feedback_timeouts", configure)
    module.BodyControlNode._configure_operational_limits(node)
    assert configure.call_args_list == [
        call("a", 1.0, 0.4, 0.5),
        call("b", 1.0, 0.4, 0.5),
    ]
    for sample in snapshots.values():
        sample.current_state = module.MotorState.CLOSED_LOOP_CONTROL
        sample.last_heartbeat_time = 9.4
        sample.last_encoder_estimate_time = 9.8
    assert node._ready_motor_names() == {"a", "b"}
    snapshots["b"].last_heartbeat_time = 9.0
    assert node._ready_motor_names() == {"a"}


@pytest.mark.parametrize("value", [0.0, -1.0, float("nan"), float("inf")])
def test_node_rejects_invalid_timeout_before_motor_changes(body_io, monkeypatch, value):
    module, node, _ = body_io
    node.declare_parameter = lambda name, default, descriptor: SimpleNamespace(
        value=value if name == "encoder_timeout_seconds" else default
    )
    configure = Mock()
    monkeypatch.setattr(module.motor_actions, "set_feedback_timeouts", configure)
    with pytest.raises(ValueError, match="encoder_timeout_seconds"):
        module.BodyControlNode._configure_operational_limits(node)
    configure.assert_not_called()


def test_reboot_uses_configured_sparse_axis_board_group(body_io, monkeypatch):
    module, node, axes = body_io
    axes["a"].axis_id = 7
    axes["b"].axis_id = 19
    axes["a"].controller_reboot_axis = axes["b"].controller_reboot_axis = 7
    send = Mock(return_value=True)
    monkeypatch.setattr(module.motor_actions, "reboot", send)
    response = SimpleNamespace(sent_boards=[], success=False)
    request = SimpleNamespace(actuator_names=["b"], all_controllers=False)
    module.BodyControlNode._reboot_controllers(node, request, response)
    assert response.success
    assert response.sent_boards == [7]
    send.assert_called_once_with("a")


@pytest.fixture
def wired_profile():
    from mapping_fixture import profile_values

    from catbot_description import load_profile

    profile = profile_values()
    profile["foundation"] = {
        "can_bus": {joint["mc"]["bus"]: {} for joint in profile["joints"].values()}
    }
    return load_profile(profile)


def test_profile_is_configured_before_its_hash_is_published(
    body_io, monkeypatch, wired_profile
):
    from catbot_description import profile_hash

    module, node, _ = body_io
    profile = wired_profile
    configured = []
    node.create_publisher = Mock()
    monkeypatch.setattr(module, "QoSProfile", SimpleNamespace)
    monkeypatch.setattr(
        module, "DurabilityPolicy", SimpleNamespace(TRANSIENT_LOCAL="retained")
    )

    def configure(**kwargs):
        configured.append(dict(kwargs["file_kv_generator"]("unused")))
        node.create_publisher.assert_not_called()

    monkeypatch.setattr(module, "configure_device", configure)
    module.BodyControlNode._configure_hardware(node, "", json.dumps(profile))
    assert set(configured[0]["actuator"]) == {
        joint["actuator_name"] for joint in profile["joints"].values()
    }
    assert configured[0]["odrive_motor"] == {
        joint["actuator_name"]: joint["mc"] for joint in profile["joints"].values()
    }
    publisher_args = node.create_publisher.call_args.args
    assert publisher_args[1] == "/body/description"
    assert publisher_args[2].durability == "retained"
    assert node.description_pub.publish.call_args.args[0].data == profile_hash(profile)


def test_failed_profile_configuration_does_not_advertise_agreement(
    body_io, monkeypatch, wired_profile
):
    module, node, _ = body_io
    node.create_publisher = Mock()
    monkeypatch.setattr(
        module, "configure_device", Mock(side_effect=RuntimeError("CAN unavailable"))
    )
    with pytest.raises(RuntimeError, match="CAN unavailable"):
        module.BodyControlNode._configure_hardware(node, "", json.dumps(wired_profile))
    node.create_publisher.assert_not_called()


def test_legacy_hardware_file_does_not_claim_profile_agreement(body_io, monkeypatch):
    module, node, _ = body_io
    node.create_publisher = Mock()
    configure = Mock()
    monkeypatch.setattr(module, "configure_device", configure)
    module.BodyControlNode._configure_hardware(node, "/hardware/custom.json", "")
    configure.assert_called_once_with("/hardware/custom.json")
    node.create_publisher.assert_not_called()


def test_trajectory_defaults_pushed_once_when_all_axes_fresh_and_idle(body_io):
    module, node, snapshots = body_io
    push = module.BodyControlNode._push_trajectory_defaults_once
    # Stale heartbeat: no push yet.
    snapshots["b"].last_heartbeat_time = 0.0
    push(node, snapshots, 10.1)
    module.actuator_actions.configure_trajectory_default.assert_not_called()
    snapshots["b"].last_heartbeat_time = 10.0
    # Calibration state: caps are deliberate, do not overwrite.
    snapshots["b"].current_state = module.MotorState.FULL_CALIBRATION_SEQUENCE
    push(node, snapshots, 10.1)
    module.actuator_actions.configure_trajectory_default.assert_not_called()
    snapshots["b"].current_state = module.MotorState.IDLE
    push(node, snapshots, 10.1)
    assert module.actuator_actions.configure_trajectory_default.call_args_list == [
        call("a"),
        call("b"),
    ]
    assert node.trajectory_defaults_pushed
    push(node, snapshots, 11.1)
    assert module.actuator_actions.configure_trajectory_default.call_count == 2


def test_trajectory_defaults_failure_logs_and_retries(body_io):
    module, node, snapshots = body_io
    module.actuator_actions.configure_trajectory_default.side_effect = [True, False]
    push = module.BodyControlNode._push_trajectory_defaults_once
    push(node, snapshots, 10.1)
    assert not node.trajectory_defaults_pushed
    assert "b" in node.trajectory_defaults_error
    node.get_logger().error.assert_called_once()
    # Throttled retry, then success clears the error.
    push(node, snapshots, 10.5)
    assert module.actuator_actions.configure_trajectory_default.call_count == 2
    module.actuator_actions.configure_trajectory_default.side_effect = None
    module.actuator_actions.configure_trajectory_default.return_value = True
    for motor in snapshots.values():
        motor.last_heartbeat_time = motor.last_encoder_estimate_time = 11.1
    push(node, snapshots, 11.2)
    assert node.trajectory_defaults_pushed
    assert node.trajectory_defaults_error == ""


@pytest.mark.parametrize("operation", ["idle", "emergency", "fault_stop", "recover"])
def test_stop_restores_all_capped_axes_even_if_recovery_is_rejected(
    body_io, monkeypatch, operation
):
    module, node, _ = body_io
    node.calibration_capped.update(node.actuator_names)
    restore = Mock(return_value=True)
    monkeypatch.setattr(
        module.actuator_actions, "configure_trajectory_default", restore
    )
    command(body_io, operation)
    assert restore.call_args_list == [call("a"), call("b")]
    assert not node.calibration_capped


def test_restore_failure_is_reported_and_retried(body_io, monkeypatch):
    module, node, _ = body_io
    node.calibration_capped.update(node.actuator_names)
    restore = Mock(side_effect=[False, True, True])
    monkeypatch.setattr(
        module.actuator_actions, "configure_trajectory_default", restore
    )
    result = command(body_io, "emergency")
    assert not result.success and "Profile limit restore failed: a" == result.message
    assert node.calibration_capped == {"a"}
    assert command(body_io, "emergency").success
    assert not node.calibration_capped


def test_failed_cap_send_still_restores_partially_configured_axes(body_io, monkeypatch):
    module, node, _ = body_io
    cap = Mock(side_effect=[False, True])
    restore = Mock(return_value=True)
    monkeypatch.setattr(module.actuator_actions, "configure_trajectory_capped", cap)
    monkeypatch.setattr(
        module.actuator_actions, "configure_trajectory_default", restore
    )
    request = SimpleNamespace(
        actuator_names=["a", "b"],
        operation="trajectory_cap",
        state=0,
        value=3.0,
        accel_value=2.0,
    )
    result = module.BodyControlNode._motor_command(node, request, SimpleNamespace())
    assert not result.success
    assert node.calibration_capped == {"a", "b"}
    assert command(body_io, "emergency").success
    assert restore.call_args_list == [call("a"), call("b")]


def test_shutdown_restores_caps_before_closing_can(body_io, monkeypatch):
    module, node, _ = body_io
    node.calibration_capped.update(node.actuator_names)
    events = []
    monkeypatch.setattr(
        module.motor_actions,
        "set_axis_state",
        lambda name, state: events.append(("idle", name)),
    )
    monkeypatch.setattr(
        module.actuator_actions,
        "configure_trajectory_default",
        lambda name: events.append(("restore", name)) or True,
    )
    monkeypatch.setattr(module.can_actions, "get_names", lambda: ("can0",))
    monkeypatch.setattr(
        module.can_actions, "close", lambda name: events.append(("close", name))
    )
    module.BodyControlNode.shutdown_hardware(node)
    assert events == [
        ("idle", "a"),
        ("idle", "b"),
        ("restore", "a"),
        ("restore", "b"),
        ("close", "can0"),
    ]


def test_foundation_startup_does_not_overwrite_caps_between_calibration_states(body_io):
    module, node, snapshots = body_io
    node.calibration_capped.add("a")
    module.BodyControlNode._push_trajectory_defaults_once(node, snapshots, 10.1)
    module.actuator_actions.configure_trajectory_default.assert_not_called()


def test_trajectory_default_reset_syncs_tuning_parameters(body_io, monkeypatch):
    """A remaining reset (startup push/calibration restore/explicit
    trajectory_default) must reach the tuning panel: parameters are synced
    to the retained profile values instead of showing pre-reset tuning."""
    module, node, snapshots = body_io
    node.actuator_names = module.JOINT_GROUPS["knee"]
    node.ordered_motor_names = list(node.actuator_names)
    for axis in node.actuator_names:
        snapshots[axis] = SimpleNamespace(**vars(snapshots["a"]))
    # Operator had tuned knee to 7/9; profile retained values are 1/40.
    node.tuning = {}
    for axis in node.actuator_names:
        node.tuning[f"{axis}.speed_motor_turns_s"] = 7.0
        node.tuning[f"{axis}.accel_motor_turns_s2"] = 9.0
    node.tuning["knee.speed_motor_turns_s"] = 7.0
    node.tuning["knee.accel_motor_turns_s2"] = 9.0
    monkeypatch.setattr(
        module.actuator_actions,
        "get_trajectory_velocity_motor_turns",
        lambda axis: 1.0,
    )
    monkeypatch.setattr(
        module.actuator_actions,
        "get_trajectory_acceleration_motor_turns",
        lambda axis: 40.0,
    )
    sent = []

    def set_parameters(parameters):
        sent.extend(parameters)
        # Mirror rclpy invoking the on-set callback during set_parameters.
        result = module.BodyControlNode._tune(node, parameters)
        return [result for _ in parameters]

    node.set_parameters = set_parameters
    speed_write = Mock(return_value=True)
    monkeypatch.setattr(module.actuator_actions, "set_trajectory_speed", speed_write)
    assert command(body_io, "trajectory_default", list(node.actuator_names)).success
    assert {(p.name, p.value) for p in sent} == {
        *((f"{axis}.speed_motor_turns_s", 1.0) for axis in node.actuator_names),
        *((f"{axis}.accel_motor_turns_s2", 40.0) for axis in node.actuator_names),
        ("knee.speed_motor_turns_s", 1.0),
        ("knee.accel_motor_turns_s2", 40.0),
    }
    assert node.tuning["knee.speed_motor_turns_s"] == 1.0
    assert node.tuning["knee.accel_motor_turns_s2"] == 40.0
    # Sync records only; it must not bounce back as CAN tuning writes.
    speed_write.assert_not_called()


def test_tuning_sync_recomputes_mixed_group_and_skips_when_current(
    body_io, monkeypatch
):
    module, node, _ = body_io
    node.actuator_names = module.JOINT_GROUPS["flexion"]
    node.tuning = {
        "flexion.speed_motor_turns_s": 2.0,
        "flexion.accel_motor_turns_s2": 3.0,
    }
    for axis in node.actuator_names:
        node.tuning[f"{axis}.speed_motor_turns_s"] = 2.0
        node.tuning[f"{axis}.accel_motor_turns_s2"] = 3.0
    speeds = dict(zip(node.actuator_names, (2.0, 2.0, 5.0, 2.0)))
    monkeypatch.setattr(
        module.actuator_actions,
        "get_trajectory_velocity_motor_turns",
        speeds.__getitem__,
    )
    monkeypatch.setattr(
        module.actuator_actions,
        "get_trajectory_acceleration_motor_turns",
        lambda axis: 3.0,
    )
    sent = []
    node.set_parameters = lambda parameters: (
        sent.extend(parameters)
        or [SimpleNamespace(successful=True) for _ in parameters]
    )
    module.BodyControlNode._sync_tuning_parameters(node)
    # Per-axis change made the group mixed; only drifted values are sent.
    assert {(p.name, p.value) for p in sent} == {
        (f"{node.actuator_names[2]}.speed_motor_turns_s", 5.0),
        ("flexion.speed_motor_turns_s", -1.0),
    }
    assert node.tuning["flexion.speed_motor_turns_s"] == -1.0
    sent.clear()
    module.BodyControlNode._sync_tuning_parameters(node)
    assert sent == []
