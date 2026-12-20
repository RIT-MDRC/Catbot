"""Bounded, background heartbeat diagnostics; no additional CAN/ROS receivers."""

import contextlib
import json
import os
import queue
import threading
import time
from collections.abc import Callable, Mapping
from pathlib import Path
from typing import TYPE_CHECKING, TypedDict

if TYPE_CHECKING:
    from component.motor.odrive_motor import ODriveMotorState

    from catbot_interfaces.msg import BodyErrorState


class _LossPeak(TypedDict):
    monotonic: float
    heartbeat_age_ms: float | None
    state: int
    axis_error_flags: int


class _AxisFault(TypedDict):
    flags: int
    messages: list[str]


class _AxisRecord(TypedDict):
    name: str
    axis_id: int
    state: int
    heartbeat: bool
    ready: bool
    heartbeat_age_ms: float | None
    encoder_age_ms: float | None
    faults: dict[str, _AxisFault]


class _WriterFields(TypedDict, total=False):
    written_wall_time: float
    writer_delay_ms: float
    host: Mapping[str, object]
    receive: Mapping[str, object]


class _HeartbeatRecord(_WriterFields):
    """One bounded diagnostic JSON record; writer fields are added on write."""

    version: int
    event: str
    wall_time: float
    monotonic: float
    changes: dict[str, int]
    axes: list[_AxisRecord]
    worst_missing_heartbeat: dict[str, _LossPeak]
    queue_dropped: int


def _read_counter(name: str) -> int | None:
    with contextlib.suppress(OSError):
        return int((Path("/sys/class/net/can0/statistics") / name).read_text())
    return None


def host_health() -> dict[
    str, float | int | dict[str, int | None] | list[float] | None
]:
    result: dict[str, float | int | dict[str, int | None] | list[float] | None] = {
        "process_cpu_seconds": time.process_time(),
        "pid": os.getpid(),
    }
    counters: dict[str, int | None] = {}
    for name in (
        "rx_packets",
        "rx_dropped",
        "rx_errors",
        "rx_over_errors",
        "tx_packets",
        "tx_errors",
    ):
        counters[name] = _read_counter(name)
    result["can0"] = counters
    result["load_average"] = None
    with contextlib.suppress(OSError):
        result["load_average"] = list(os.getloadavg())
    return result


class HeartbeatDiagnostics:
    def __init__(
        self,
        path: str | Path,
        receive_health: Callable[[], Mapping[str, object]],
        *,
        host: Callable[[], Mapping[str, object]] = host_health,
        max_bytes: int = 5 * 1024 * 1024,
        queue_size: int = 32,
    ) -> None:
        self.path = Path(path).expanduser()
        self.receive_health, self.host, self.max_bytes = receive_health, host, max_bytes
        self.queue: queue.Queue[_HeartbeatRecord] = queue.Queue(maxsize=queue_size)
        self.stop = threading.Event()
        self.error = ""
        self.dropped = 0
        self.pattern: tuple[bool, ...] | None = None
        self.changes: dict[str, int] = {}
        self.loss_peaks: dict[str, _LossPeak] = {}
        self.last_record = float("-inf")
        self.thread = threading.Thread(
            target=self._write, name="heartbeat-diagnostics", daemon=True
        )
        self.thread.start()

    def observe(
        self,
        message: "BodyErrorState",
        motors: Mapping[str, "ODriveMotorState"],
        now: float | None = None,
    ) -> None:
        now = time.monotonic() if now is None else now
        pattern = tuple(a.heartbeat_available for a in message.actuators)
        initial = self.pattern is None
        if self.pattern is not None and pattern != self.pattern:
            for a, before in zip(message.actuators, self.pattern, strict=False):
                if before != a.heartbeat_available:
                    change = "restored" if a.heartbeat_available else "lost"
                    key = f"{a.actuator_name}:{change}"
                    self.changes[key] = self.changes.get(key, 0) + 1
        self.pattern = pattern
        for axis in message.actuators:
            if not axis.heartbeat_available:
                heartbeat = motors[axis.actuator_name].last_heartbeat_time
                age = None if heartbeat is None else (now - heartbeat) * 1000
                previous = self.loss_peaks.get(axis.actuator_name)
                if previous is None or (
                    age is not None
                    and (
                        previous["heartbeat_age_ms"] is None
                        or age > previous["heartbeat_age_ms"]
                    )
                ):
                    self.loss_peaks[axis.actuator_name] = {
                        "monotonic": now,
                        "heartbeat_age_ms": age,
                        "state": axis.axis_state,
                        "axis_error_flags": axis.axis_error_flags,
                    }
        if now - self.last_record < (1.0 if self.changes else 5.0):
            return
        axes: list[_AxisRecord] = []
        for a in message.actuators:
            motor = motors[a.actuator_name]
            hb = motor.last_heartbeat_time
            encoder = motor.last_encoder_estimate_time
            axes.append({
                "name": a.actuator_name,
                "axis_id": a.axis_id,
                "state": a.axis_state,
                "heartbeat": a.heartbeat_available,
                "ready": a.ready,
                "heartbeat_age_ms": None if hb is None else (now - hb) * 1000,
                "encoder_age_ms": None if encoder is None else (now - encoder) * 1000,
                "faults": {
                    field: {
                        "flags": getattr(a, field + "_error_flags"),
                        "messages": list(getattr(a, field + "_error_messages")),
                    }
                    for field in (
                        "axis",
                        "motor",
                        "encoder",
                        "sensorless",
                        "controller",
                    )
                },
            })
        record: _HeartbeatRecord = {
            "version": 1,
            "event": "startup"
            if initial
            else "heartbeat_change"
            if self.changes
            else "periodic",
            "wall_time": time.time(),
            "monotonic": now,
            "changes": dict(self.changes),
            "axes": axes,
            "worst_missing_heartbeat": dict(self.loss_peaks),
            "queue_dropped": self.dropped,
        }
        self.last_record = now
        try:
            self.queue.put_nowait(record)
        except queue.Full:
            self.dropped += 1
        else:
            self.changes.clear()
            self.loss_peaks.clear()

    def _write(self) -> None:
        while not self.stop.is_set() or not self.queue.empty():
            try:
                record = self.queue.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                self._write_record(record)
            except (
                OSError,
                ValueError,
                TypeError,
                RuntimeError,
                AttributeError,
            ) as error:
                # Diagnostic failure must never stop motor state processing.
                self.error = str(error)
            finally:
                self.queue.task_done()

    def _write_record(self, record: _HeartbeatRecord) -> None:
        record["written_wall_time"] = time.time()
        record["writer_delay_ms"] = (time.monotonic() - record["monotonic"]) * 1000
        record["host"] = self.host()
        record["receive"] = self.receive_health()
        text = json.dumps(record, allow_nan=False)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        if self.path.exists() and self.path.stat().st_size >= self.max_bytes:
            first, second = (
                Path(str(self.path) + ".1"),
                Path(str(self.path) + ".2"),
            )
            if first.exists():
                first.replace(second)
            self.path.replace(first)
        with self.path.open("a", encoding="utf-8") as stream:
            stream.write(text + "\n")

    def close(self) -> None:
        self.stop.set()
        self.thread.join(timeout=1.0)
