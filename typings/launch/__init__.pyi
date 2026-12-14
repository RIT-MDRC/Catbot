"""Minimal declarations for ROS 2 ``launch`` (absent outside a ROS install).

Only the names this repository's launch files import; arguments are left
untyped because the real API is substitution-heavy.
"""

from typing import Any

class LaunchDescription:
    def __init__(self, entities: Any = ...) -> None: ...
