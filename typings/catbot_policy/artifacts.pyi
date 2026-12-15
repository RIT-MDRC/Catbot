from pathlib import Path

def resolve_downloaded(
    directory: str | Path,
    run_id: str = ...,
    checkpoint: str = ...,
    *,
    entity: str = ...,
    project: str = ...,
) -> Path: ...
