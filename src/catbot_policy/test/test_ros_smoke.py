"""Exercise actual ROS messages when ROS is installed; never address foundation."""

import json
import math
import os
import tempfile
import time
import unittest
from pathlib import Path

FIXTURES = Path(__file__).resolve().parents[3] / "tests/fixtures"


def feedback_values():
    return json.loads((FIXTURES / "contract.json").read_text())["feedback"]


def make_bundle(root):
    (root / "run_worker.py").touch()
    (root / "uv.lock").touch()
    fixture = json.loads((FIXTURES / "contract.json").read_text())
    (root / "policy.json").write_text(json.dumps(fixture["metadata"]))
    (root / "mapping.json").write_text(json.dumps(fixture["mapping"]))
    return root


import pytest
import rclpy
from catbot_policy.node import PolicyNode
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from rclpy.impl.implementation_singleton import rclpy_implementation  # noqa: F401
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message, serialize_message

from catbot_interfaces.msg import (
    PolicyAction,
    PolicyActionAck,
    PolicyFeedback,
    PolicyMetrics,
)


@pytest.mark.ros
class RosSmokeTests(unittest.TestCase):
    def test_feedback_to_remapped_actuator_commands(self):
        with tempfile.TemporaryDirectory() as temporary:
            from mapping_fixture import profile_values

            bundle = make_bundle(Path(temporary))
            mapping = json.loads((bundle / "mapping.json").read_text())
            description = profile_values(mapping)
            prefix = f"/policy_smoke_{os.getpid()}"
            rclpy.init(
                args=[
                    "--ros-args",
                    "-p",
                    f"policy_bundle:={bundle}",
                    "-p",
                    "robot_description:=" + json.dumps(json.dumps(description)),
                    "-p",
                    f"policy_worker_project:={bundle}",
                    "-p",
                    f"policy_uv_executable:={FIXTURES / 'fake_worker.py'}",
                    "-p",
                    "action_session:=smoke",
                    "-r",
                    f"/orin/policy/action:={prefix}/output",
                    "-r",
                    f"/rpi/supervisor/action_ack:={prefix}/ack",
                    "-r",
                    f"/policy/feedback:={prefix}/feedback",
                    "-r",
                    f"/policy/cmd_vel:={prefix}/cmd_vel",
                    "-r",
                    f"/policy/metrics:={prefix}/metrics",
                ]
            )
            executor = SingleThreadedExecutor()
            policy = None
            probe = None
            try:
                policy = PolicyNode()
                probe = rclpy.create_node(
                    "policy_smoke_probe", use_global_arguments=False
                )
                executor.add_node(policy)
                executor.add_node(probe)
                received = []
                metrics = []
                probe.create_subscription(
                    PolicyMetrics, f"{prefix}/metrics", metrics.append, 1
                )
                acknowledgements = probe.create_publisher(
                    PolicyActionAck, f"{prefix}/ack", 1
                )

                def accept(message):
                    received.append(message.command)
                    self.assertEqual(message.session, "smoke")
                    self.assertGreater(message.stamp.sec, 0)
                    acknowledgements.publish(
                        PolicyActionAck(
                            session=message.session,
                            sequence=message.sequence,
                            forwarded=True,
                        )
                    )

                probe.create_subscription(PolicyAction, f"{prefix}/output", accept, 1)
                feedback_pub = probe.create_publisher(
                    PolicyFeedback,
                    f"{prefix}/feedback",
                    QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
                )
                velocity_pub = probe.create_publisher(Twist, f"{prefix}/cmd_vel", 1)

                def spin_for(seconds):
                    deadline = time.monotonic() + seconds
                    while time.monotonic() < deadline:
                        executor.spin_once(timeout_sec=0.01)

                spin_for(0.3)
                self.assertEqual(received, [])
                feedback = PolicyFeedback()
                for name, value in feedback_values().items():
                    if name in ("previous_contact", "has_stance"):
                        value = [bool(item) for item in value]
                    setattr(feedback, name, value)
                feedback.joint_positions = [
                    0.1 if i % 3 != 2 else -0.01 for i in range(12)
                ]
                # Negative-sign knees must also lie within their logical limits.
                velocity = Twist()
                velocity.linear.x = 0.8
                deadline = time.monotonic() + 5
                while (
                    not received or policy.command[0] < 0.7
                ) and time.monotonic() < deadline:
                    feedback_pub.publish(feedback)
                    velocity_pub.publish(velocity)
                    spin_for(0.03)
                self.assertTrue(received, "No actuator command received")
                self.assertAlmostEqual(policy.command[0], 0.8, places=5)
                self.assertEqual(
                    list(received[0].actuator_names), policy.mapping["actuator_names"]
                )
                self.assertEqual(len(received[0].positions_degrees), 12)
                self.assertNotEqual(received[0].positions_degrees[0], 0)
                policy.report_metrics()
                deadline = time.monotonic() + 2
                while not metrics and time.monotonic() < deadline:
                    spin_for(0.03)
                self.assertTrue(metrics, "No typed policy metrics received")
                message = deserialize_message(
                    serialize_message(metrics[-1]), PolicyMetrics
                )
                self.assertGreater(message.published_hz, 0)
                self.assertGreater(message.sample_count, 0)
                self.assertTrue(math.isfinite(message.inference_p95_ms))
                self.assertEqual(message.control_interval_ms, policy.dt * 1000)
                self.assertGreater(message.stamp.sec, 0)
                spin_for(0.4)
                count = len(received)
                spin_for(0.1)
                self.assertEqual(
                    len(received), count, "Commands continued after feedback timeout"
                )
            finally:
                executor.shutdown()
                if policy is not None:
                    policy.destroy_node()
                if probe is not None:
                    probe.destroy_node()
                rclpy.shutdown()


if __name__ == "__main__":
    unittest.main()
