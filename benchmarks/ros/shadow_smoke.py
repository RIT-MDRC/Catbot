"""Synthetic peer for the network-isolated Docker shadow test only."""

import os
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import UInt64
from std_srvs.srv import Trigger

from catbot_interfaces.msg import (
    ActuatorErrorState,
    ActuatorKinematicState,
    ActuatorPositionCommand,
    BodyErrorState,
    BodyKinematicState,
    OrinHeartbeat,
    PolicyAction,
    PolicyActionAck,
    SupervisorHealth,
    SupervisorStatus,
)

LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
BEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
PREFIX = "/shadow/rpi/supervisor/"


def main() -> None:
    if (
        os.environ.get("ROS_LOCALHOST_ONLY") != "1"
        or not Path("/.dockerenv").exists()
        or Path("/proc/net/route").read_text(encoding="utf-8").splitlines()[1:]
    ):
        raise RuntimeError("Run only in a Docker container with --network none")
    rclpy.init()
    node = Node("shadow_fixture")
    try:
        exercise(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def trigger(node: Node, name: str) -> None:
    client = node.create_client(Trigger, PREFIX + name)
    if not client.wait_for_service(timeout_sec=2.0):
        raise RuntimeError(name)
    future = client.call_async(Trigger.Request())
    end = time.monotonic() + 2.0
    while not future.done() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.01)
    result = future.result() if future.done() else None
    if result is None or not result.success:
        raise RuntimeError(f"shadow {name} failed")


def exercise(node: Node) -> None:
    state = node.create_publisher(BodyErrorState, "/body/state/error", LATCH)
    angles = node.create_publisher(BodyKinematicState, "/body/state/position", BEST)
    health = node.create_publisher(SupervisorStatus, "/rpi/supervisor/status", LATCH)
    probe = node.create_publisher(UInt64, "/orin/supervisor/probe", 1)
    peer = node.create_publisher(OrinHeartbeat, "/orin/supervisor/heartbeat", 1)
    action = node.create_publisher(PolicyAction, "/orin/policy/action", 1)
    reference = node.create_publisher(PolicyActionAck, "/rpi/supervisor/action_ack", 1)
    acks: list[PolicyActionAck] = []
    moves: list[ActuatorPositionCommand] = []
    statuses: list[SupervisorStatus] = []
    node.create_subscription(PolicyActionAck, PREFIX + "action_ack", acks.append, 1)
    node.create_subscription(
        ActuatorPositionCommand, "/shadow/body/control/position", moves.append, 1
    )
    node.create_subscription(
        SupervisorStatus, PREFIX + "status", statuses.append, LATCH
    )

    def spin(seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.005)

    def link(session: str, identifier: int) -> None:
        state.publish(
            BodyErrorState(
                actuators=[
                    ActuatorErrorState(
                        actuator_name="flk",
                        heartbeat_available=True,
                        ready=True,
                        axis_state=8,
                    )
                ]
            )
        )
        angles.publish(
            BodyKinematicState(
                actuators=[
                    ActuatorKinematicState(
                        actuator_name="flk", valid=True, position_degrees=5.0
                    )
                ]
            )
        )
        health.publish(
            SupervisorStatus(
                health=SupervisorHealth(
                    available=True,
                    sample_monotonic_seconds=time.monotonic(),
                    interface_state="up",
                    temperature_available=True,
                    temperature_c=52.0,
                )
            )
        )
        probe.publish(UInt64(data=identifier))
        spin(0.025)
        peer.publish(
            OrinHeartbeat(
                session=session,
                sequence=1,
                probe_id=identifier,
                preflight_passed=True,
                policy_ready=True,
                policy_verified=True,
            )
        )
        spin(0.06)

    spin(1.0)
    link("old", 1)
    trigger(node, "run")
    spin(0.05)
    link("new", 2)
    expected = []
    for seq, accepted in [(1, True), (2, True), (3, False)]:
        if not accepted:
            trigger(node, "emergency")
        msg = PolicyAction(
            session="new",
            sequence=seq,
            startup_hold=seq == 1,
            command=ActuatorPositionCommand(
                actuator_names=["flk"], positions_degrees=[4.0 + seq]
            ),
        )
        msg.stamp = node.get_clock().now().to_msg()
        expected.append(
            PolicyActionAck(session="new", sequence=seq, forwarded=accepted)
        )
        reference.publish(expected[-1])
        action.publish(msg)
        spin(0.06)
    if acks != expected or [list(m.positions_degrees) for m in moves] != [[5.0], [6.0]]:
        raise RuntimeError(
            f"acks={acks}, commands={moves}, "
            f"statuses={[(s.mode, s.reason) for s in statuses[-6:]]}"
        )
    if not statuses or statuses[-1].mode != "emergency":
        raise RuntimeError("missing emergency status")
    node.get_logger().info("Shadow hold, running and emergency checks passed")


if __name__ == "__main__":
    main()
