"""Operator command staleness in the policy adapter, without ROS bindings."""

import importlib.util
import math
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from catbot_policy.configuration import POLICY_DEFAULTS, POLICY_PARAMETERS


@pytest.fixture
def adapter(monkeypatch):
    modules = {
        "rclpy": {},
        "rclpy.node": {"Node": object},
        "rclpy.qos": dict.fromkeys(
            ("DurabilityPolicy", "QoSProfile", "ReliabilityPolicy"), Mock()
        ),
        "geometry_msgs.msg": {"Twist": object},
        "std_msgs.msg": {"String": object},
        "catbot_interfaces.msg": {
            "ActuatorPositionCommand": object,
            "PolicyAction": object,
            "PolicyActionAck": object,
            "PolicyReady": SimpleNamespace,
            "PolicyFeedback": object,
            "PolicyMetrics": SimpleNamespace,
        },
    }
    for name, attrs in modules.items():
        module = ModuleType(name)
        module.__dict__.update(attrs)
        monkeypatch.setitem(sys.modules, name, module)
    path = Path(__file__).parents[1] / "catbot_policy/node.py"
    spec = importlib.util.spec_from_file_location("command_adapter_test", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    clock = {"now": 100.0}
    monkeypatch.setattr(module.time, "monotonic", lambda: clock["now"])
    node = SimpleNamespace(
        last_tick=None,
        last_step_started=float("-inf"),
        startup_activation_rate=None,
        startup_hold=False,
        pending=None,
        contract_ready=True,
        feedback={"joint_positions": []},
        received=100.0,
        feedback_timeout=0.25,
        command=[0.0, 0.0, 0.0],
        command_received=float("-inf"),
        command_timeout=0.5,
        epoch=0,
        sequence=0,
        missed=0,
        busy_ticks=0,
        dt=0.02,
        worker=Mock(),
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(to_msg=lambda: "stamp")
        ),
        get_logger=lambda: Mock(),
    )
    return module.PolicyNode, node, clock


def twist(x, y, z):
    return SimpleNamespace(
        linear=SimpleNamespace(x=x, y=y), angular=SimpleNamespace(z=z)
    )


def step(policy_node, node, clock, now):
    """Run one adapter tick on fresh feedback and return the sent command."""
    clock["now"] = now
    node.received = now
    node.pending = None
    node.last_step_started = now - node.dt - 1e-8
    policy_node.tick(node)
    assert node.worker.send.call_count == 1
    payload = node.worker.send.call_args.args[0]
    node.worker.send.reset_mock()
    return payload["command"]


def test_command_timeout_is_a_declared_policy_parameter():
    assert "command_timeout" in POLICY_PARAMETERS
    value = POLICY_DEFAULTS["command_timeout"]
    assert math.isfinite(value) and value > 0


def test_no_command_ever_received_steps_on_zero(adapter):
    policy_node, node, clock = adapter
    assert step(policy_node, node, clock, 100.0) == [0.0, 0.0, 0.0]


def test_fresh_command_reaches_the_worker(adapter):
    policy_node, node, clock = adapter
    clock["now"] = 100.0
    policy_node.command_callback(node, twist(0.5, 0.1, -0.2))
    assert node.command_received == 100.0
    assert step(policy_node, node, clock, 100.4) == [0.5, 0.1, -0.2]
    # Exactly at the timeout the command is still fresh.
    assert step(policy_node, node, clock, 100.5) == [0.5, 0.1, -0.2]


def test_stale_command_steps_on_zero_without_being_cleared(adapter):
    policy_node, node, clock = adapter
    clock["now"] = 100.0
    policy_node.command_callback(node, twist(0.5, 0.1, -0.2))
    assert step(policy_node, node, clock, 100.6) == [0.0, 0.0, 0.0]
    # The stored command is kept; only the stepped command is zeroed, so a
    # later fresh message (below) is what restores motion.
    assert node.command == [0.5, 0.1, -0.2]


def test_fresh_message_after_staleness_restores_the_command(adapter):
    policy_node, node, clock = adapter
    clock["now"] = 100.0
    policy_node.command_callback(node, twist(0.5, 0.0, 0.0))
    assert step(policy_node, node, clock, 101.0) == [0.0, 0.0, 0.0]
    clock["now"] = 101.0
    policy_node.command_callback(node, twist(-0.3, 0.2, 0.1))
    assert step(policy_node, node, clock, 101.2) == [-0.3, 0.2, 0.1]


def test_rejected_command_does_not_refresh_the_timestamp(adapter):
    policy_node, node, clock = adapter
    clock["now"] = 100.0
    policy_node.command_callback(node, twist(0.5, 0.0, 0.0))
    clock["now"] = 100.4
    policy_node.command_callback(node, twist(float("nan"), 0.0, 0.0))
    assert node.command == [0.5, 0.0, 0.0]
    assert node.command_received == 100.0
    assert step(policy_node, node, clock, 100.6) == [0.0, 0.0, 0.0]
