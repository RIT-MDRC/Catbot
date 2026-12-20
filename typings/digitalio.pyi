"""Minimal declarations for Blinka ``digitalio`` enums.

The installed module builds these by reassigning ``None`` members after
class creation, so a type checker reads every member as ``None``. Only
the names this repository imports are declared.
"""

from enum import Enum

class Direction(Enum):
    INPUT = ...
    OUTPUT = ...

class Pull(Enum):
    UP = ...
    DOWN = ...
