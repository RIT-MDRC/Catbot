"""Compare matching pairs of Phase 0 Python and Phase 2 Rust timing runs."""

import argparse
import json
import sys
from pathlib import Path

from metrics import repeated_comparison


def read(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase_zero", type=Path)
    parser.add_argument("rust_session", type=Path)
    parser.add_argument("--repeat", nargs=2, action="append", type=Path, default=[])
    args = parser.parse_args()
    pairs = [(args.phase_zero, args.rust_session), *args.repeat]
    result = repeated_comparison([(read(a), read(b)) for a, b in pairs])
    sys.stdout.write(json.dumps(result, indent=2, allow_nan=False) + "\n")
    raise SystemExit(0 if result["pass"] else 1)
