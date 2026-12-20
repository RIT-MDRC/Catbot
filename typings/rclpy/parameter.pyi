"""Type declarations for ``rclpy.parameter``."""

from enum import Enum
from typing import Generic, TypeVar

_T = TypeVar("_T")

ParameterValue = (
    bool
    | int
    | float
    | str
    | bytes
    | list[bool]
    | list[int]
    | list[float]
    | list[str]
    | list[bytes]
)

class Parameter(Generic[_T]):
    """ROS parameter; ``_T`` is the declared value type where known."""

    class Type(Enum):
        NOT_SET = 0
        BOOL = 1
        INTEGER = 2
        DOUBLE = 3
        STRING = 4
        BYTE_ARRAY = 5
        BOOL_ARRAY = 6
        INTEGER_ARRAY = 7
        DOUBLE_ARRAY = 8
        STRING_ARRAY = 9

    name: str
    value: _T
    def __init__(
        self,
        name: str,
        type_: Parameter.Type | None = None,
        value: _T | None = None,
    ) -> None: ...
