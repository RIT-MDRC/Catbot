"""Type declarations for ``rclpy.executors``."""

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from rclpy.node import Node

class _ExternalShutdownError(Exception): ...

# Upstream rclpy name; alias keeps the stub lint-clean.
ExternalShutdownException = _ExternalShutdownError

class Executor:
    def __init__(self) -> None: ...

class SingleThreadedExecutor(Executor):
    def add_node(self, node: Node) -> bool: ...
    def spin_once(self, timeout_sec: float | None = None) -> None: ...
    def shutdown(self, timeout_sec: float | None = None) -> bool: ...

class MultiThreadedExecutor(Executor):
    def __init__(self, num_threads: int | None = None) -> None: ...
