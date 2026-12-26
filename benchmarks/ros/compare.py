"""Compare the original Python probe with a single Rust supervisor session."""

import argparse
import json
import sys
from pathlib import Path

from metrics import supervisor_comparison

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase_zero", type=Path)
    parser.add_argument("rust_session", type=Path)
    args = parser.parse_args()
    result = supervisor_comparison(
        json.loads(args.phase_zero.read_text(encoding="utf-8")),
        json.loads(args.rust_session.read_text(encoding="utf-8")),
    )
    sys.stdout.write(json.dumps(result, indent=2) + "\n")
    raise SystemExit(0 if result["pass"] else 1)
