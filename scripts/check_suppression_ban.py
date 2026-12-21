#!/usr/bin/env python3
"""Fail if any inline lint/type suppression appears in the tree.

Inline suppressions (the comment forms listed in ``_PATTERN_PARTS``) are
banned in ``src/``, ``tests/`` and ``scripts/`` so a rule cannot be
silenced at the call site. The only escape hatch is a named
per-file-ignores entry in ``ruff.toml`` or a ty baseline entry, both
visible in review. Excluded: ``external/``, the symlinked
catbot-common packages (linted in catbot-common itself), foundation
samples, and this script (its pattern is also built dynamically so it
never matches itself).

Usage: ``python3 scripts/check_suppression_ban.py [root]`` where root
defaults to the repository root. Exit 0 when clean, 1 on any hit.
"""

import logging
import re
import sys
from pathlib import Path

_PATTERN_PARTS = (
    "no" + "qa",
    "type" + ": ignore",
    "ty" + ": ignore",
    "pyright" + ": ignore",
    "pylint" + ": disable",
    "fmt" + r": (?:off|skip)",
    "ruff" + r": (?:ignore|file-ignore|" + "no" + "qa)",
)
logger = logging.getLogger(__name__)
PATTERN = re.compile("|".join(_PATTERN_PARTS))
PROJECT_ROOT_DIR = Path(__file__).resolve().parents[1]

SCAN_DIRS = ("src", "tests", "scripts")
EXCLUDED_PARTS = (
    ("src", "catbot_description"),
    ("src", "catbot_interfaces"),
    ("src", "catbot_supervisor"),
    ("src", "foundation", "foundation", "samples"),
    ("external",),
)


def is_excluded(relative: Path) -> bool:
    parts = relative.parts
    return any(parts[: len(prefix)] == prefix for prefix in EXCLUDED_PARTS)


def find_suppressions(root: Path) -> list[str]:
    hits = []
    self_path = Path(__file__).resolve()
    for scan_dir in SCAN_DIRS:
        base = root / scan_dir
        if not base.is_dir():
            continue
        for path in sorted(base.rglob("*.py")):
            if path.is_symlink() or path.resolve() == self_path:
                continue
            relative = path.relative_to(root)
            if is_excluded(relative):
                continue
            for number, line in enumerate(
                path.read_text(errors="replace").splitlines(), start=1
            ):
                if PATTERN.search(line):
                    hits.append(f"{relative}:{number}: {line.strip()}")
    return hits


def main(argv: list[str] | None = None) -> int:
    args = sys.argv[1:] if argv is None else argv
    root = Path(args[0]).resolve() if args else PROJECT_ROOT_DIR
    hits = find_suppressions(root)
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    if hits:
        logger.error("inline suppressions are banned; use ruff.toml per-file-ignores:")
        for hit in hits:
            logger.error("  %s", hit)
        return 1
    logger.info("suppression ban: clean")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
