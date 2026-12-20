from collections.abc import Callable, Sequence

from launch import LaunchDescriptionEntity

class DeclareLaunchArgument(LaunchDescriptionEntity):
    def __init__(self, name: str, *, default_value: str = ...) -> None: ...

class OpaqueFunction(LaunchDescriptionEntity):
    def __init__(
        self, *, function: Callable[[object], Sequence[LaunchDescriptionEntity]]
    ) -> None: ...

class Shutdown(LaunchDescriptionEntity):
    def __init__(self, *, reason: str | None = ...) -> None: ...
