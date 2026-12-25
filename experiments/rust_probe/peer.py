"""Python counterpart of the Rust node. No hardware dependencies."""

import sys
import time
from typing import Protocol

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from catbot_interfaces.msg import PolicyAction, PolicyActionAck
from catbot_interfaces.srv import RunScript

PREFIX = "/rust_probe/"
BEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
PERIOD = 0.02
EVERY = 10
AXES = 12
STOP = 2


class Reply(Protocol):
    def result(self) -> RunScript.Response | None: ...


def echo(
    request: RunScript.Request, response: RunScript.Response
) -> RunScript.Response:
    response.success = True
    response.message = request.name
    return response


def main() -> None:
    rclpy.init()
    node = Node("rust_probe")
    ack = node.create_publisher(PolicyActionAck, PREFIX + "ack", 1)
    status = node.create_publisher(PolicyActionAck, PREFIX + "status", LATCHED)
    ticks = node.create_publisher(PolicyAction, PREFIX + "tick", BEST)
    client = node.create_client(RunScript, PREFIX + "peer")
    node.create_service(RunScript, PREFIX + "echo", echo)
    node.declare_parameter("level", 0)

    def change(params: list) -> SetParametersResult:
        for p in params:
            if p.name == "level":
                if p.value not in (0, 1, 2):
                    return SetParametersResult(successful=False)
                status.publish(PolicyActionAck(sequence=p.value))
        return SetParametersResult(successful=True)

    node.add_on_set_parameters_callback(change)

    def action(msg: PolicyAction) -> None:
        valid = (
            list(msg.command.positions_degrees) == [float(msg.sequence)] * 12
            and len(msg.command.actuator_names) == AXES
        )
        ack.publish(
            PolicyActionAck(session=msg.session, sequence=msg.sequence, forwarded=valid)
        )

        sys.stdout.write(f"ack {msg.sequence}\n")

    node.create_subscription(PolicyAction, PREFIX + "action", action, 1)
    start = time.monotonic_ns()
    count = 0

    def tick() -> None:
        nonlocal count
        count += 1
        name = str(count)
        ticks.publish(PolicyAction(sequence=time.monotonic_ns() - start, session=name))
        sys.stdout.write(f"tick {count}\n")
        if count % EVERY == 0:

            def done(future: Reply) -> None:
                response = future.result()
                if response is None or not response.success or response.message != name:
                    raise RuntimeError("wrong peer response")
                sys.stdout.write(f"verified {name}\n")

            client.call_async(RunScript.Request(name=name)).add_done_callback(done)

    node.create_timer(PERIOD, tick)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while node.get_parameter("level").value != STOP:
            executor.spin_once()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
