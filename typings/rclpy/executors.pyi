"""Type declarations for ``rclpy.executors``."""

class _ExternalShutdownError(Exception): ...

# Upstream rclpy name; alias keeps the stub lint-clean.
ExternalShutdownException = _ExternalShutdownError

class Executor:
    def __init__(self) -> None: ...

class SingleThreadedExecutor(Executor): ...

class MultiThreadedExecutor(Executor):
    def __init__(self, num_threads: int | None = None) -> None: ...
