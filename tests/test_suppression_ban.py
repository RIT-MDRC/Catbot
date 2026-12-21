"""Negative controls for the inline-suppression ban.

scripts/check_suppression_ban.py must pass on the real tree and fail
on a planted suppression in a scratch tree.
"""

import importlib.util
from pathlib import Path

PROJECT_ROOT_DIR = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    "check_suppression_ban", PROJECT_ROOT_DIR / "scripts/check_suppression_ban.py"
)
if SPEC is None or SPEC.loader is None:
    raise ImportError("cannot load scripts/check_suppression_ban.py")
ban = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(ban)

PLANTED = "x = 1  # " + "no" + "qa: F401\n"
PLANTED_RUFF_IGN = "x = 1  # " + "ruff" + ": ignore[F401]\n"
PLANTED_RUFF_FILE_IGN = "# " + "ruff" + ": file-ignore[F401]\n"
PLANTED_RUFF_NQ = "# " + "ruff" + ": " + "no" + "qa\n"


def test_real_tree_is_clean():
    assert ban.find_suppressions(PROJECT_ROOT_DIR) == []
    assert ban.main([str(PROJECT_ROOT_DIR)]) == 0


def test_planted_suppression_fails(tmp_path):
    (tmp_path / "src").mkdir()
    (tmp_path / "src" / "planted.py").write_text(PLANTED)
    hits = ban.find_suppressions(tmp_path)
    assert len(hits) == 1
    assert "planted.py:1" in hits[0]
    assert ban.main([str(tmp_path)]) == 1


def test_samples_and_external_excluded(tmp_path):
    samples = tmp_path / "src/foundation/foundation/samples"
    samples.mkdir(parents=True)
    (samples / "sample.py").write_text(PLANTED)
    assert ban.find_suppressions(tmp_path) == []


def test_planted_ruff_syntax_fails(tmp_path):
    (tmp_path / "src").mkdir()
    for name, planted in (
        ("ruff_ignore.py", PLANTED_RUFF_IGN),
        ("ruff_file_ignore.py", PLANTED_RUFF_FILE_IGN),
        ("ruff_nq.py", PLANTED_RUFF_NQ),
    ):
        (tmp_path / "src" / name).write_text(planted)
    hits = ban.find_suppressions(tmp_path)
    assert len(hits) == 3
    assert ban.main([str(tmp_path)]) == 1
