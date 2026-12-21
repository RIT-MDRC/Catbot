"""Run manifest verification in the existing locked uv environment."""

import importlib
import sys
from pathlib import Path

import nox

PROJECT_ROOT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(PROJECT_ROOT_DIR / "scripts"))
runner = importlib.import_module("verify")


@nox.session(python=False)
def verify(session: nox.Session) -> None:
    """Run local steps; pass runner options after --."""
    code = runner.main(session.posargs, session=session)
    if code:
        session.error(f"verification failed (exit {code})")
