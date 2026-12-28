"""Record requested workload alongside pytest's authoritative JUnit results."""

import json
import os
import sys
from pathlib import Path

output = Path(os.environ["CAN_BENCH_DIR"])
report = {
    "transport": "vcan" if os.environ.get("CATBOT_TEST_VCAN") == "1" else "memory",
    "seed": int(os.environ.get("CAN_SEED", "25")),
    "faults_requested": int(os.environ.get("CAN_FAULTS", "100")),
    "cycles_requested": int(os.environ.get("CAN_CYCLES", "3")),
    "seconds_requested": float(os.environ.get("CAN_SECONDS", "0")),
    "pytest_args": sys.argv[2:],
    "pytest_exit_code": int(sys.argv[1]),
    "results": "tests.xml",
}
(output / "report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
