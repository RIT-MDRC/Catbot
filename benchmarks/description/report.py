"""Reject unequal results before summarizing paired batch timings."""

import hashlib
import json
import platform
import statistics
import sys
from pathlib import Path

OPERATIONS = ("load", "hash", "mapping", "foundation")


def compare(python: dict, rust: dict) -> None:
    if set(python) != set(OPERATIONS) or set(rust) != set(OPERATIONS):
        raise ValueError("missing or unexpected operation")
    for name in OPERATIONS:
        left = python[name]["result"]
        right = rust[name]["result"]
        if json.dumps(left, sort_keys=True) != json.dumps(right, sort_keys=True):
            raise ValueError(f"{name} outputs differ")
        if name == "foundation" and (
            list(left) != list(right)
            or any(
                list(left[k]) != list(right[k])
                for k in ("actuator", "odrive_motor", "actuator_motion_profile")
            )
        ):
            raise ValueError("foundation device order differs")


def summarize(folder: Path, count: int, rounds: int) -> dict:
    if min(rounds, count) < 1:
        raise ValueError("rounds and count must be positive")
    samples: dict[str, dict[str, list[float]]] = {
        op: {"python": [], "rust": []} for op in OPERATIONS
    }
    for index in range(rounds):
        pair = {
            lang: json.loads((folder / f"{index}.{lang}").read_text(encoding="utf-8"))
            for lang in ("python", "rust")
        }
        compare(pair["python"], pair["rust"])
        for op, series in samples.items():
            for lang, values in series.items():
                elapsed = pair[lang][op]["elapsed_ns"]
                if type(elapsed) is not int or elapsed <= 0:
                    raise ValueError(f"invalid timing for {lang} {op}")
                values.append(elapsed / count)
    metrics = {}
    for op, series in samples.items():
        py = statistics.median(series["python"])
        rs = statistics.median(series["rust"])
        metrics[op] = {
            "batch_means_ns": series,
            "python_median_ns": py,
            "rust_median_ns": rs,
            "python_over_rust": py / rs,
        }
    return metrics


def main() -> None:
    folder = Path(sys.argv[1])
    count, rounds = map(int, sys.argv[2:4])
    metrics = summarize(folder, count, rounds)
    report = {
        "parity_pass": True,
        "platform": platform.platform(),
        "python": platform.python_version(),
        "rust": sys.argv[4],
        "revision": sys.argv[5],
        "common_revision": sys.argv[6],
        "input_sha256": hashlib.sha256(
            (folder / "input.json").read_bytes()
        ).hexdigest(),
        "iterations_per_batch": count,
        "rounds": rounds,
        "metrics": metrics,
    }
    json.dump(report, sys.stdout, indent=2, allow_nan=False)
    sys.stderr.write("operation       Python us      Rust us      Python/Rust\n")
    for name, row in metrics.items():
        sys.stderr.write(
            f"{name:12} {row['python_median_ns'] / 1000:12.3f}"
            f" {row['rust_median_ns'] / 1000:12.3f} {row['python_over_rust']:12.2f}x\n"
        )


if __name__ == "__main__":
    main()
