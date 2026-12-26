"""Type declarations for ``rclpy.node``, typed to this repository's use.

Only the Node surface the Pi supervisor and Foundation nodes call.
Publishers, subscriptions, services, and clients stay generic over
their message/service types so call sites keep checking.
"""

from collections.abc import Awaitable, Callable
from typing import Final, Generic, Protocol, TypeVar

from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.callback_groups import CallbackGroup
from rclpy.clock import Clock
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile
from rclpy.task import Future

_MsgT = TypeVar("_MsgT")
_ReqT = TypeVar("_ReqT")
_RespT = TypeVar("_RespT")
_ValueT = TypeVar("_ValueT")
_ReqT_co = TypeVar("_ReqT_co", covariant=True)
_RespT_co = TypeVar("_RespT_co", covariant=True)

class ServiceType(Protocol[_ReqT_co, _RespT_co]):
    """Generated ROS service class carrying nested Request/Response."""

    Request: Final[type[_ReqT_co]]
    Response: Final[type[_RespT_co]]

class Publisher(Generic[_MsgT]):
    def publish(self, msg: _MsgT) -> None: ...
    def get_subscription_count(self) -> int: ...

class Subscription(Generic[_MsgT]): ...
class Service(Generic[_ReqT, _RespT]): ...

class Client(Generic[_ReqT, _RespT]):
    def call_async(self, request: _ReqT) -> Future[_RespT]: ...
    def service_is_ready(self) -> bool: ...
    def wait_for_service(self, timeout_sec: float | None = None) -> bool: ...

class Timer:
    def cancel(self) -> None: ...
    def reset(self) -> None: ...

class Logger:
    def debug(self, message: str, *args: object) -> None: ...
    def info(self, message: str, *args: object) -> None: ...
    def warning(self, message: str, *args: object) -> None: ...
    def error(self, message: str, *args: object) -> None: ...
    def fatal(self, message: str, *args: object) -> None: ...

class Node:
    def __init__(self, node_name: str, *, namespace: str = ...) -> None: ...
    def count_publishers(self, topic_name: str) -> int: ...
    def create_publisher(
        self,
        msg_type: type[_MsgT],
        topic: str,
        qos_profile: int | QoSProfile,
        *,
        callback_group: CallbackGroup | None = None,
    ) -> Publisher[_MsgT]: ...
    def create_subscription(
        self,
        msg_type: type[_MsgT],
        topic: str,
        callback: Callable[[_MsgT], None],
        qos_profile: int | QoSProfile,
        *,
        callback_group: CallbackGroup | None = None,
    ) -> Subscription[_MsgT]: ...
    def create_service(
        self,
        srv_type: type[ServiceType[_ReqT, _RespT]],
        srv_name: str,
        callback: Callable[[_ReqT, _RespT], _RespT | Awaitable[_RespT]],
        *,
        callback_group: CallbackGroup | None = None,
    ) -> Service[_ReqT, _RespT]: ...
    def create_client(
        self,
        srv_type: type[ServiceType[_ReqT, _RespT]],
        srv_name: str,
        *,
        callback_group: CallbackGroup | None = None,
    ) -> Client[_ReqT, _RespT]: ...
    def create_timer(
        self,
        timer_period_sec: float,
        callback: Callable[[], None],
        *,
        callback_group: CallbackGroup | None = None,
    ) -> Timer: ...
    def declare_parameter(
        self,
        name: str,
        value: _ValueT,
        descriptor: ParameterDescriptor | None = None,
    ) -> Parameter[_ValueT]: ...
    # Value type depends on the declaration, unknown at this call.
    def get_parameter(self, name: str) -> Parameter: ...
    def set_parameters(
        self, parameters: list[Parameter]
    ) -> list[SetParametersResult]: ...
    def add_on_set_parameters_callback(
        self,
        callback: Callable[[list[Parameter]], SetParametersResult],
    ) -> None: ...
    def get_clock(self) -> Clock: ...
    def get_logger(self) -> Logger: ...
    def destroy_node(self) -> None: ...
