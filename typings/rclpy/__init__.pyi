"""Type declarations for ``rclpy`` (absent outside a ROS install)."""

from rclpy.executors import Executor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

def init(
    *,
    args: list[str] | None = None,
    signal_handler_options: SignalHandlerOptions = ...,
) -> None: ...
def spin(node: Node, executor: Executor | None = None) -> None: ...
def spin_once(
    node: Node,
    *,
    executor: Executor | None = None,
    timeout_sec: float | None = None,
) -> None: ...
def ok() -> bool: ...
def shutdown() -> None: ...
def try_shutdown() -> None: ...
