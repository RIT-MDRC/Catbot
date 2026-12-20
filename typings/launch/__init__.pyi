"""Minimal declarations for ROS 2 ``launch`` (absent outside a ROS install).

Only the names this repository's launch files import, typed to those
call sites.
"""

from collections.abc import Iterable

class LaunchDescriptionEntity: ...

class LaunchDescription:
    def __init__(self, entities: Iterable[LaunchDescriptionEntity] = ...) -> None: ...
