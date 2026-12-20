"""Run manifest verification in the existing locked uv environment."""

import sys
from pathlib import Path

import nox

sys.path.insert(0, str(Path(__file__).resolve().parent / "scripts"))
import verify as runner


@nox.session(python=False)
def verify(session: nox.Session) -> None:
    """Run local steps; pass runner options after --."""
    code = runner.main(session.posargs, session=session)
    if code:
        session.error(f"verification failed (exit {code})")
