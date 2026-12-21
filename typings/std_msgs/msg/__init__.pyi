"""Type declarations for the ``std_msgs.msg`` types this repository uses."""

class String:
    data: str
    def __init__(self, *, data: str = "") -> None: ...

class UInt64:
    data: int
    def __init__(self, *, data: int = 0) -> None: ...
