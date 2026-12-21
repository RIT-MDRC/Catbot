"""Type declarations for ``rclpy.time``."""

from builtin_interfaces.msg import Time as TimeMsg

class Time:
    nanoseconds: int
    def __init__(self, *, nanoseconds: int = 0) -> None: ...
    def to_msg(self) -> TimeMsg: ...
