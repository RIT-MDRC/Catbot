"""Supervised actions are stamped at publish time, without ROS bindings."""

import importlib.util
import queue
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

NAMES = [f"joint_{index}" for index in range(12)]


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
            "ActuatorPositionCommand": SimpleNamespace,
            "PolicyAction": SimpleNamespace,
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
    spec = importlib.util.spec_from_file_location("stamp_adapter_test", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    clock = {"monotonic": 100.0, "stamp": "step-send stamp"}
    monkeypatch.setattr(module.time, "monotonic", lambda: clock["monotonic"])
    node = SimpleNamespace(
        last_tick=None,
        last_step_started=float("-inf"),
        startup_activation_rate=None,
        pending=None,
        contract_ready=True,
        feedback={"joint_positions": []},
        received=100.0,
        feedback_timeout=0.25,
        command=[0.0, 0.0, 0.0],
        command_received=100.0,
        command_timeout=0.5,
        epoch=0,
        sequence=0,
        missed=0,
        busy_ticks=0,
        dt=0.02,
        worker=SimpleNamespace(send=Mock(), events=queue.Queue()),
        worker_timeout=2.0,
        gate_pending={},
        mapping={
            "actuator_names": NAMES,
            "minimum_degrees": [-180.0] * 12,
            "maximum_degrees": [180.0] * 12,
        },
        supervised=True,
        action_session="session",
        action_sequence=0,
        publisher=Mock(),
        startup_hold=False,
        startup_sequences=set(),
        discarded=0,
        published=0,
        samples=[],
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(to_msg=lambda: clock["stamp"])
        ),
        get_logger=lambda: Mock(),
    )
    return module.PolicyNode, node, clock


def test_action_is_stamped_at_publish_not_at_step_send(adapter):
    policy_node, node, clock = adapter
    policy_node.tick(node)
    assert node.pending is not None
    # The pending step carries no stamp: it is taken when the finished
    # action is published, so inference and transport time do not
    # consume the Pi gate's stamp-age budget.
    assert "stamp" not in node.pending
    assert node.worker.send.call_args.args[0]["type"] == "step"
    clock["stamp"] = "publish stamp"
    node.worker.events.put(
        {
            "type": "action",
            "id": node.pending["id"],
            "actuator_names": NAMES,
            "positions_degrees": [0.0] * 12,
            "inference_seconds": 0.001,
        }
    )
    policy_node.poll(node)
    message = node.publisher.publish.call_args.args[0]
    assert message.stamp == "publish stamp"
    assert message.sequence == 1
    assert node.pending["accepted"] is True
