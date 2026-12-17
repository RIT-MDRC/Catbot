"""Tests for the ty baseline-growth check."""

import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "check_ty_baseline.py"


def write_baseline(path, entries):
    files = {}
    for filename, rule in entries:
        files.setdefault(filename, []).append({
            "rule": rule,
            "startColumn": 1,
            "endColumn": 2,
            "lineCount": 1,
        })
    path.write_text(json.dumps({"version": 0, "files": files}))


def run(base, current):
    return subprocess.run(
        [sys.executable, str(SCRIPT), str(base), str(current)],
        capture_output=True,
        text=True,
        check=False,
    )


def test_shrunk_baseline_passes(tmp_path):
    base, current = tmp_path / "base.json", tmp_path / "current.json"
    write_baseline(base, [("a.py", "invalid-argument-type")] * 2)
    write_baseline(current, [("a.py", "invalid-argument-type")])
    result = run(base, current)
    assert result.returncode == 0, result.stdout


def test_grown_baseline_fails(tmp_path):
    base, current = tmp_path / "base.json", tmp_path / "current.json"
    write_baseline(base, [("a.py", "invalid-argument-type")])
    write_baseline(current, [("a.py", "invalid-argument-type")] * 2)
    result = run(base, current)
    assert result.returncode == 1
    assert "grew" in result.stdout


def test_new_file_rule_fails_even_if_total_shrinks(tmp_path):
    base, current = tmp_path / "base.json", tmp_path / "current.json"
    write_baseline(base, [("a.py", "invalid-argument-type")] * 3)
    write_baseline(current, [("b.py", "unresolved-attribute")])
    result = run(base, current)
    assert result.returncode == 1
