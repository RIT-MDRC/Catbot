"""Fail if the ty diagnostic baseline grew versus a base baseline.

Usage: check_ty_baseline.py BASE_JSON [CURRENT_JSON]
Baselines may only shrink: total entries and per-file/per-rule counts
must not increase. Exit 0 when shrunk or unchanged, 1 when grown.
"""

import json
import sys
from collections import Counter
from pathlib import Path


def counts(path: Path) -> Counter[tuple[str, str]]:
    """Count baseline entries per (file, rule)."""
    data = json.loads(path.read_text())
    result: Counter[tuple[str, str]] = Counter()
    for filename, entries in data.get("files", {}).items():
        for entry in entries:
            result[filename, entry["rule"]] += 1
    return result


def main(argv: list[str] | None = None) -> int:
    """Compare current baseline against base; report any growth."""
    args = sys.argv[1:] if argv is None else argv
    if not args:
        print("usage: check_ty_baseline.py BASE_JSON [CURRENT_JSON]")
        return 2
    base = counts(Path(args[0]))
    current = counts(Path(args[1]) if len(args) > 1 else Path("ty-baseline.json"))
    grown = {
        key: (base.get(key, 0), count)
        for key, count in current.items()
        if count > base.get(key, 0)
    }
    if grown:
        print("ty baseline grew (baselines may only shrink):")
        for (filename, rule), (before, after) in sorted(grown.items()):
            print(f"  {filename} {rule}: {before} -> {after}")
        print(f"total: {sum(base.values())} -> {sum(current.values())}")
        return 1
    print(f"ty baseline ok: {sum(base.values())} -> {sum(current.values())} entries")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
