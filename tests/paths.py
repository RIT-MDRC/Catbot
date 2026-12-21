"""Shared root directories for tests."""

from pathlib import Path

PROJECT_ROOT_DIR = Path(__file__).resolve().parents[1]
FOUNDATION_ROOT_DIR = PROJECT_ROOT_DIR / "src/foundation/foundation"
SUPERVISOR_PI_ROOT_DIR = (
    PROJECT_ROOT_DIR / "src/catbot_supervisor_pi/catbot_supervisor_pi"
)
