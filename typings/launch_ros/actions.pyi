from launch import LaunchDescriptionEntity
from launch.actions import Shutdown

class Node(LaunchDescriptionEntity):
    def __init__(
        self,
        *,
        package: str,
        executable: str,
        output: str = ...,
        additional_env: dict[str, str] = ...,
        parameters: list[dict[str, object]] = ...,
        on_exit: Shutdown = ...,
    ) -> None: ...
