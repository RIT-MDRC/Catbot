"""Exercise the real Foundation callbacks over an exclusively software CAN bus."""

import json
import logging
import math
import os
import socket
import struct
import time
from pathlib import Path
from types import SimpleNamespace
from uuid import uuid4

import can
import pytest
from catbot_supervisor.core import ActionGate, Mode
from component.actuator import motion_profile_actions
from component.can import can_actions
from foundation.configuration import FOUNDATION_DEFAULTS
from state_management import register_device

from benchmarks.can.drive import TRAP, Drive, Op, ProtocolError, State, decode, frame
from tests.foundation_module import load_body_module
from tests.paths import FOUNDATION_ROOT_DIR


def bus_options():
    if os.environ.get("CATBOT_TEST_VCAN") == "1":
        # Never accept a user-selected interface, or share the host CAN namespace.
        if {name for _, name in socket.if_nameindex()} != {"lo", "cbtest0"} or not Path(
            "/sys/devices/virtual/net/cbtest0"
        ).is_dir():
            raise RuntimeError("requires isolated cbtest0 virtual network")
        return {"interface": "socketcan", "channel": "cbtest0", "ignore_config": True}
    return {"interface": "virtual", "channel": uuid4().hex, "ignore_config": True}


@pytest.fixture(scope="module")
def transport():

    options = bus_options()
    host = can_actions.CanBus(silence=True, bus_config=options)
    barrier = can.BufferedReader()
    host.notifier.add_listener(barrier)
    try:
        with can.Bus(**options) as peer:
            yield host, peer, barrier
    finally:
        can_actions.close(host)


def f32(value):
    return struct.unpack("<f", struct.pack("<f", value))[0]


class Rig:
    def __init__(self, module, transport, monkeypatch):

        self.host, self.peer, self.barrier = transport
        self.now = 100.0
        self.trace = []
        self.drives = {}
        self.module = module
        clock = SimpleNamespace(monotonic=lambda: self.now)
        for owner in (module, module.motor_actions):
            monkeypatch.setattr(owner, "time", clock)
        monkeypatch.setattr(self.host, "listeners", {})
        self.sent = sum(self.host.tx_commands.values())
        config = json.loads(
            (FOUNDATION_ROOT_DIR / "pinconfig.json").read_text(encoding="utf-8")
        )
        # Only parse these data sections. Never initialize the real bus or GPIO.
        for section, owner in [
            ("actuator_motion_profile", motion_profile_actions),
            ("odrive_motor", module.motor_actions),
            ("actuator", module.actuator_actions),
        ]:
            ctx = owner.ctx
            monkeypatch.setattr(ctx, "store", {})
            monkeypatch.setattr(ctx, "stored_keys", set())
            assert ctx.parse_device is not None
            for name, data in config[section].items():
                if section == "odrive_motor":
                    data["bus"] = self.host
                register_device(ctx, name, ctx.parse_device(data, name))
        motors = module.motor_actions.ctx.store
        self.names = sorted(motors, key=lambda name: motors[name].axis_id)
        assert len(set(self.names)) == len(self.host.listeners) == 12
        for name in self.names:
            motor = motors[name]
            actuator = module.actuator_actions.ctx.store[name]
            self.drives[name] = Drive(
                motor.axis_id,
                f32(motor.position_min),
                f32(motor.position_max),
                f32(actuator.trajectory_velocity_motor_turns),
                f32(actuator.trajectory_acceleration_motor_turns),
                f32(module.actuator_actions.position_to_motor_turns(name, 0.0)),
            )
        self.node = object.__new__(module.BodyControlNode)
        self.node.ordered_motor_names = self.names
        self.node.actuator_names = tuple(self.names)
        self.node.motion_inhibited = False
        self.node.emergency_disarm = False
        self.node.get_logger = lambda: logging.getLogger("bench.can")
        for key, value in FOUNDATION_DEFAULTS.items():
            setattr(self.node, key, value)
        self.node.tuning_reconciler = module.TuningReconciler(
            tuple(self.names),
            module.JOINT_GROUPS,
            self.node.retained_limits(),
            ordered_names=self.names,
        )
        self.feedback()
        assert self.command("trajectory")
        self.check(*[
            (name, op) for name in self.names for op in (Op.MODE, Op.SPEED, Op.ACCEL)
        ])

    def inject(self, *messages):
        for message in messages:
            self.peer.send(message, timeout=1)
        for expected in messages:
            received = self.barrier.get_message(timeout=1)
            assert received is not None, self.host.notifier.exception
            assert received.arbitration_id == expected.arbitration_id
            assert received.data == expected.data

    def feedback(self, *names):
        for name in names or self.names:
            self.inject(*self.drives[name].feedback())

    def command(self, operation, *names, state=0):
        request = SimpleNamespace(
            actuator_names=list(names),
            operation=operation,
            state=state,
            value=0.0,
            accel_value=0.0,
        )
        return self.node.motor_command(request, SimpleNamespace()).success

    def move(self, names, values, *, manual=False):
        self.node.position_callback(
            SimpleNamespace(actuator_names=names, positions_degrees=values),
            auto_arm=manual,
        )

    def check(self, *expected):
        # Match the full ordered list. Verify IDs independently from Foundation's DBC.
        total = sum(self.host.tx_commands.values())
        assert total - self.sent == len(expected), (total - self.sent, expected)
        self.sent = total
        for name, op, *args in expected:
            message = self.peer.recv(timeout=1)
            assert message is not None
            drive = self.drives[name]
            assert message.arbitration_id == drive.axis * 32 + op
            if args:
                assert message.data == frame(drive.axis, op, *args).data
            drive.apply(message)
            self.trace.append((message.arbitration_id, bytes(message.data)))
        assert self.peer.recv(timeout=0) is None

    def arm(self, *names):
        names = names or self.names
        assert self.command("state", *names, state=State.ARMED)
        self.check(*[(n, Op.STATE, State.ARMED) for n in names])
        self.feedback(*names)

    def emergency(self):
        assert self.command("emergency")
        self.check(*[(n, Op.STATE, State.IDLE) for n in self.names])
        self.feedback()


@pytest.fixture
def rig(monkeypatch, transport):
    bench = Rig(load_body_module(monkeypatch), transport, monkeypatch)
    yield bench
    bench.check()


def test_all_axes_and_transmissions(rig):
    rig.arm()
    names = rig.names[::-1]
    targets = [i - 6.0 for i in range(len(names))]
    rig.move(names, targets)
    rig.check(*[(name, Op.POSITION) for name in names])
    for name, degrees in zip(names, targets, strict=True):
        drive = rig.drives[name]
        assert drive.target is not None
        observed = rig.module.actuator_actions.motor_turns_to_position(
            name, drive.target
        )
        assert observed == pytest.approx(degrees, abs=0.0001)
        for _ in range(400):
            previous = drive.velocity
            drive.advance(0.02)
            assert abs(drive.velocity) <= drive.max_speed
            assert abs(drive.velocity - previous) <= drive.max_accel * 0.02 + 1e-9
        assert drive.position == pytest.approx(drive.target, abs=1e-5)
    rig.feedback()
    assert rig.node.ready_motor_names() == set(names)


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf, 999.0, -999.0])
def test_whole_batch_rejected_before_io(rig, bad):
    rig.arm()
    rig.move(rig.names, [1.0] * 11 + [bad])
    rig.check()


def test_manual_waits_for_arm_and_emergency_cancels_it(rig):
    name = rig.names[0]
    rig.move([name], [3.0])
    rig.check()
    rig.move([name], [3.0], manual=True)
    rig.check((name, Op.MODE, *TRAP), (name, Op.STATE, State.ARMED))
    late = rig.drives[name].feedback()[1]
    rig.emergency()
    rig.inject(late)
    rig.move([name], [3.0], manual=True)
    assert not rig.command("recover")
    rig.check()
    rig.feedback(name)
    assert rig.command("recover")
    rig.move([name], [3.0])
    rig.check()
    rig.move([name], [3.0], manual=True)
    rig.check((name, Op.MODE, *TRAP), (name, Op.STATE, State.ARMED))
    rig.feedback(name)
    rig.check((name, Op.POSITION))


@pytest.mark.parametrize("state", [State.CALIBRATION, State.HOME, State.ARMED])
def test_emergency_interrupts_state(rig, state):
    name = rig.names[0]
    assert rig.command("state", name, state=state)
    rig.check((name, Op.STATE, state))
    rig.feedback(name)
    rig.emergency()
    assert not rig.command("state", name, state=State.ARMED)
    assert not rig.command("recover", name)
    rig.move([name], [0.0], manual=True)
    rig.check()
    assert rig.command("recover")
    assert all(d.state == State.IDLE and d.target is None for d in rig.drives.values())


def test_fault_stop_holds_only_healthy_axes(rig):
    rig.arm()
    failed = rig.names[0]
    rig.drives[failed].error = 256
    rig.feedback(failed)
    assert rig.command("fault_stop")
    rig.check(
        (failed, Op.STATE, State.IDLE),
        *[(n, Op.POSITION, rig.drives[n].position, 0, 0) for n in rig.names[1:]],
    )
    rig.feedback()
    assert not rig.command("recover")
    assert rig.command("clear_errors", failed)
    rig.check((failed, Op.CLEAR))
    rig.feedback(failed)
    assert rig.command("recover")
    rig.move([failed], [1.0])
    rig.check()


@pytest.mark.parametrize("stream", ["heartbeat", "encoder"])
def test_single_missing_stream_blocks_motion_at_deadline(rig, stream):
    name = rig.names[0]
    rig.arm(name)
    drive = rig.drives[name]
    other = 0 if stream == "heartbeat" else 1
    rig.now += getattr(rig.node, stream + "_timeout_seconds")
    rig.inject(drive.feedback()[other])
    rig.move([name], [0.0])
    rig.check((name, Op.POSITION))
    rig.now += 0.000001
    rig.move([name], [2.0])
    rig.check()
    rig.feedback(name)
    rig.check()


def test_transport_send_failure_disarms_batch(rig, monkeypatch):
    rig.arm()
    send = rig.host.bus.send

    def fail_second(msg):
        if msg.arbitration_id == rig.drives[rig.names[1]].axis * 32 + Op.POSITION:
            raise can.CanOperationError("simulated disconnect")
        send(msg)

    monkeypatch.setattr(rig.host.bus, "send", fail_second)
    rig.move(rig.names, [1.0] * 12)
    rig.check(
        (rig.names[0], Op.POSITION),
        # The motor driver idles the failed axis before Foundation idles the batch.
        (rig.names[1], Op.STATE, State.IDLE),
        *[(n, Op.STATE, State.IDLE) for n in rig.names],
    )


def test_mode_and_feedforward_wire_vectors(rig):
    name = rig.names[1]
    rig.arm(name)
    motor = rig.module.motor_actions
    assert motor.set_target_position(name, -0.125, 1.25, -0.25, auto_arm=False)
    msg = rig.peer.recv(timeout=1)
    assert msg is not None
    assert msg.arbitration_id == rig.drives[name].axis * 32 + 12
    assert msg.data == bytes.fromhex("000000be e204 06ff")
    assert decode(msg)[2] == (-0.125, 1250, -250)
    rig.sent += 1


@pytest.mark.parametrize(
    "change",
    [
        {"is_extended_id": True},
        {"is_remote_frame": True},
        {"is_error_frame": True},
        {"is_fd": True},
        {"dlc": 7},
        {"data": b"\0" * 7},
        {"arbitration_id": 31},
        {"data": struct.pack("<fhh", math.nan, 0, 0)},
    ],
)
def test_invalid_wire_rejected(change):
    message = frame(0, Op.POSITION, 0.0, 0, 0)
    for key, value in change.items():
        setattr(message, key, value)
    with pytest.raises(ProtocolError):
        decode(message)


def test_monitor_negative_controls():
    drive = Drive(4, -1.0, 1.0, 1.0, 1.0, 0.0)
    target = frame(4, Op.POSITION, 0.0, 0, 0)
    with pytest.raises(ProtocolError, match="expected axis"):
        drive.apply(frame(5, Op.STATE, State.ARMED))
    with pytest.raises(ProtocolError, match="without healthy"):
        drive.apply(target)
    drive.apply(frame(4, Op.MODE, *TRAP))
    drive.apply(frame(4, Op.STATE, State.ARMED))
    with pytest.raises(ProtocolError, match="missing trajectory"):
        drive.apply(target)
    for bad in [frame(4, Op.SPEED, 1.5), frame(4, Op.ACCEL, -1.0, 1.0)]:
        with pytest.raises(ProtocolError, match="cap"):
            drive.apply(bad)
    drive.apply(frame(4, Op.SPEED, 1.0))
    drive.apply(frame(4, Op.ACCEL, 1.0, 1.0))
    with pytest.raises(ProtocolError, match="unsafe position"):
        drive.apply(frame(4, Op.POSITION, 1.1, 0, 0))
    drive.apply(target)
    drive.apply(frame(4, Op.REBOOT))
    assert drive.target is None
    assert drive.state == State.IDLE
    with pytest.raises(ProtocolError, match="without healthy"):
        drive.apply(target)


def test_delayed_arm_does_not_resurrect_target(rig):
    name = rig.names[0]
    rig.move([name], [1.0], manual=True)
    rig.check((name, Op.MODE, *TRAP), (name, Op.STATE, State.ARMED))
    rig.now += rig.node.motor_arm_timeout_seconds + 0.001
    rig.feedback(name)
    rig.check((name, Op.STATE, State.IDLE))
    assert rig.drives[name].target is None


def test_controller_reboot_requires_reconfiguration(rig):
    name = rig.names[0]
    rig.arm(name)
    assert rig.module.motor_actions.reboot(name)
    rig.check((name, Op.REBOOT))
    rig.feedback(name)
    rig.move([name], [2.0])
    rig.check()
    assert rig.command("trajectory", name)
    rig.check((name, Op.MODE, *TRAP), (name, Op.SPEED), (name, Op.ACCEL))
    rig.arm(name)
    rig.move([name], [2.0])
    rig.check((name, Op.POSITION))


def test_encoder_and_heartbeat_burst(rig):
    name = rig.names[0]
    rig.arm(name)
    axis = rig.drives[name].axis
    rig.inject(*(frame(axis, Op.ESTIMATES, i / 100, 0.0) for i in range(32)))
    assert rig.module.motor_actions.get_state_snapshot(name).current_position == f32(
        0.31
    )
    for pos, vel in [(math.nan, 0.0), (0.0, math.inf)]:
        rig.inject(frame(axis, Op.ESTIMATES, pos, vel))
        rig.move([name], [1.0])
        rig.check()
    rig.feedback(name)
    rig.inject(frame(axis, Op.HEARTBEAT, 0, 8, 0, 1, 0))
    rig.move([name], [1.0])
    rig.check()
    assert rig.module.motor_actions.request_error_details(name)
    request = rig.peer.recv(timeout=1)
    assert request is not None
    assert request.is_remote_frame
    assert request.arbitration_id == axis * 32 + 4
    assert request.dlc == 8


def python_gate(events):
    gate = ActionGate()
    for op, now, args in events:
        if op == "link":
            allowed = gate.heartbeat(
                "session", int(args[0]), False, gate.probe(now), now
            )
        elif op == "action":
            names, values = zip(*(pair.split("=") for pair in args[1:]), strict=True)
            allowed = gate.action(
                "session", int(args[0]), now, now, now, names, list(map(float, values))
            )
        elif op == "enable":
            gate.mode = Mode.READY
            gate.start(now)
            allowed = True
        elif op == "stop":
            gate.emergency("stop")
            allowed = False
        else:
            assert op == "recover"
            gate.recover()
            allowed = True
        yield f"{int(allowed)} {gate.mode.value}"


def replay_gate(rig, events, decisions):
    start = len(rig.trace)
    epoch = rig.now
    accepted = []
    for (op, now, args), decision in zip(events, decisions, strict=True):
        rig.now = epoch + now
        allowed, mode = decision.split()
        if op == "enable":
            rig.arm()
        elif op == "stop" or (mode == "degraded" and not rig.node.motion_inhibited):
            rig.emergency()
        elif op == "recover":
            assert rig.command("recover")
        elif op == "action" and allowed == "1":
            accepted.append(int(args[0]))
            names, values = zip(*(pair.split("=") for pair in args[1:]), strict=True)
            rig.move(names, list(map(float, values)))
            expected = []
            for name in names:
                if int(args[0]) == 7:  # IDLE feedback invalidated the mode cache.
                    expected.append((name, Op.MODE, *TRAP))
                expected.append((name, Op.POSITION))
            rig.check(*expected)
        rig.check()
    assert accepted == [2, 3, 7]
    assert rig.node.motion_inhibited
    return rig.trace[start:]


def test_both_gates_emit_identical_can(rig):
    lines = (
        Path(__file__).with_name("events.txt").read_text(encoding="utf-8").splitlines()
    )
    events = [(op, float(now), args) for op, now, *args in map(str.split, lines)]
    rust = (
        (Path(os.environ["CAN_BENCH_DIR"]) / "rust-gate.txt")
        .read_text(encoding="utf-8")
        .splitlines()
    )
    python = list(python_gate(events))
    assert rust == python
    first = replay_gate(rig, events, python)
    assert rig.command("recover")
    assert rig.command("trajectory")
    rig.check(*[
        (name, op) for name in rig.names for op in (Op.MODE, Op.SPEED, Op.ACCEL)
    ])
    second = replay_gate(rig, events, rust)
    for language, trace in (("python", first), ("rust", second)):
        path = Path(os.environ["CAN_BENCH_DIR"]) / f"{language}-frames.json"
        path.write_text(
            json.dumps([(identifier, data.hex()) for identifier, data in trace]),
            encoding="utf-8",
        )
    assert first == second


def test_seeded_faults(rig):
    # Deterministic LCG permits replay by seed and event index.
    seed = int(os.environ.get("CAN_SEED", "25"))
    count = int(os.environ.get("CAN_FAULTS", "100"))
    assert count > 0
    rig.arm()
    for index in range(count):
        seed = (1664525 * seed + 1013904223) % 2**32
        name = rig.names[(seed >> 8) % len(rig.names)]
        drive = rig.drives[name]
        estimates, heartbeat = drive.feedback()
        rig.feedback(name)
        fault = seed % 6
        if fault == 0:
            rig.inject(frame(drive.axis, Op.HEARTBEAT, 256, 8, 0, 1, 0))
        elif fault == 1:
            rig.inject(frame(drive.axis, Op.ESTIMATES, math.nan, 0.0))
        elif fault == 2:
            rig.inject(frame(drive.axis, Op.HEARTBEAT, 0, 1, 0, 0, 0))
        elif fault == 3:
            rig.now += rig.node.encoder_timeout_seconds + 0.001
            rig.inject(heartbeat)
        elif fault == 4:
            rig.now += rig.node.heartbeat_timeout_seconds + 0.001
            rig.inject(estimates)
        else:
            rig.inject(heartbeat, estimates, heartbeat)
        target = 10000.0 if fault == 5 else 1.0
        rig.move([name], [target])
        assert sum(rig.host.tx_commands.values()) == rig.sent, (index, name, fault)
        rig.check()
        rig.feedback(name)
        rig.move([name], [1.0])
        if fault in (0, 2):
            rig.check((name, Op.MODE, *TRAP), (name, Op.POSITION))
        else:
            rig.check((name, Op.POSITION))


def test_recovery_cycles(rig):
    count = int(os.environ.get("CAN_CYCLES", "3"))
    assert count > 0
    for _ in range(count):
        rig.arm()
        rig.emergency()
        rig.move(rig.names, [0.0] * 12, manual=True)
        rig.check()
        assert rig.command("recover")
        rig.move(rig.names, [0.0] * 12)
        rig.check()


def test_sustained_stream(rig):
    seconds = float(os.environ.get("CAN_SECONDS", "0"))
    assert math.isfinite(seconds)
    assert seconds >= 0
    rig.arm()
    start = time.monotonic()
    ticks = 0
    while not ticks or time.monotonic() - start < seconds:
        rig.now += 0.02
        for drive in rig.drives.values():
            drive.advance(0.02)
        rig.feedback()
        rig.move(rig.names, [math.sin(ticks * 0.02)] * 12)
        rig.check(*[(name, Op.POSITION) for name in rig.names])
        rig.trace.clear()
        ticks += 1
        if seconds:
            time.sleep(max(0.0, start + ticks * 0.02 - time.monotonic()))
    rig.emergency()
    assert ticks >= seconds * 45


@pytest.mark.parametrize("fault", ["freeze", "jump"])
def test_encoder_disagreement_monitor(rig, fault):
    name = rig.names[0]
    drive = rig.drives[name]
    rig.arm(name)
    initial = drive.position
    rig.move([name], [3.0])
    rig.check((name, Op.POSITION))
    for _ in range(5):
        drive.advance(0.02)
        rig.now += 0.02
    rig.feedback(name)

    def tracks_model():
        observed = rig.module.motor_actions.get_state_snapshot(name).current_position
        return math.isclose(observed, drive.position, abs_tol=1e-5)

    assert tracks_model()
    corrupted = initial if fault == "freeze" else drive.position + 2.0
    rig.inject(frame(drive.axis, Op.ESTIMATES, corrupted, 0.0))
    assert not tracks_model()
    rig.emergency()
