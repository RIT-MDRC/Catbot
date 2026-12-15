from collections.abc import Iterable
from pathlib import Path

class WorkerLaunchSpec:
    command: list[str]
    environment: dict[str, str]
    @staticmethod
    def resolve(
        device: str, project: str | Path, environment: str, sync: str | bool
    ) -> tuple[str, bool]: ...
    @classmethod
    def build(
        cls,
        project: str | Path,
        uv: str,
        arguments: Iterable[str],
        *,
        device: str = ...,
        environment: str = ...,
        sync: bool = ...,
        python: str | None = ...,
    ) -> WorkerLaunchSpec: ...
