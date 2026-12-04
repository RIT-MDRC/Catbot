"""Source/installed entry point for the isolated inference environment."""

import sys
from pathlib import Path

# The uv project is data inside the shared policy package, not a ROS installation.
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
# Source checkouts keep the stdlib-only description in its own ROS package.
# Installed workspaces already expose it through site-packages.
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "catbot_description"))
from catbot_policy.worker import main

if __name__ == "__main__":
    main()
