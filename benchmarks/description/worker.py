"""Time Python operations on the exact profile passed to the Rust worker."""

import json
import sys
from collections.abc import Callable
from pathlib import Path
from time import perf_counter_ns

from foundation.configuration import profile_hardware

from catbot_description import profile_hash, resolve_profile, to_mapping


def measure(count: int, operation: Callable[[], object]) -> dict:
    output = operation()
    start = perf_counter_ns()
    for _ in range(count):
        operation()
    elapsed = perf_counter_ns() - start
    return {"result": output, "elapsed_ns": elapsed}


def main() -> None:
    raw = Path(sys.argv[1]).read_text(encoding="utf-8")
    count = int(sys.argv[2])
    if count < 1:
        raise ValueError("count must be positive")
    profile = resolve_profile(resolved=raw)
    base: dict[str, object] = {}
    results = {
        "load": measure(count, lambda: resolve_profile(resolved=raw)),
        "hash": measure(count, lambda: profile_hash(profile)),
        "mapping": measure(count, lambda: to_mapping(profile)),
        "foundation": measure(count, lambda: profile_hardware(base, profile)),
    }
    json.dump(results, sys.stdout, allow_nan=False)


if __name__ == "__main__":
    main()
