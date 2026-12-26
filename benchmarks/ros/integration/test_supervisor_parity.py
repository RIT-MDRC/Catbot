"""Run via parity.sh inside the isolated Humble image with synthetic telemetry."""

import json
import math
import os
import sys
import time
from importlib import import_module
from itertools import pairwise
from pathlib import Path

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String, UInt64
from std_srvs.srv import Trigger

from catbot_interfaces.msg import (
    ActuatorErrorState,
    ActuatorKinematicState,
    ActuatorPositionCommand,
    BodyErrorState,
    BodyKinematicState,
    OrinHeartbeat,
    PolicyAction,
    PolicyActionAck,
    SupervisorStatus,
)
from catbot_interfaces.srv import (
    ManualPosition,
    MotorCommand,
    RebootControllers,
    RunScript,
    SupervisorJob,
)

WIRE = json.loads(
    (Path(__file__).resolve().parents[3] / "tests/fixtures/contract.json").read_text(
        encoding="utf-8"
    )
)["pi_ros"]["wire"]
ENDPOINTS = WIRE["endpoints"]["rpi_supervisor"]
LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
BEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
BASE = "/rpi/supervisor/"
NAMES = os.environ.get("FIXTURE_NAMES", "flk").split(",")
POSE = {name: 5.0 + index / 8 for index, name in enumerate(NAMES)}
PARAM = import_module("rcl_interfaces.srv")
get_message = import_module("rosidl_runtime_py.utilities").get_message
Parameter = get_message("rcl_interfaces/msg/Parameter")
ParameterValue = get_message("rcl_interfaces/msg/ParameterValue")


class Peer:
    def __init__(self, node, prefix, executor, *, observer_depth=1):
        self.node = node
        self.prefix = prefix
        self.status = SupervisorStatus()
        self.commands = []
        self.acks = []
        self.moves = []
        self.motors = []
        self.jobs = []
        self.seq = 0
        self.session = "old"
        self.states = dict.fromkeys(NAMES, 1)
        self.executor = executor
        self.probe = 0
        self.homing_until = {}
        self.ticks = []
        self.sent = {}
        self.latencies = []
        self.start_foundation()
        self.link = node.create_publisher(
            OrinHeartbeat, prefix + "/orin/supervisor/heartbeat", 1
        )
        self.actions = node.create_publisher(
            PolicyAction, prefix + "/orin/policy/action", 1
        )
        node.create_subscription(
            UInt64, prefix + "/orin/supervisor/probe", self.echo, 1
        )
        node.create_subscription(
            SupervisorStatus,
            prefix + BASE + "status",
            self.update,
            QoSProfile(
                depth=observer_depth, durability=DurabilityPolicy.TRANSIENT_LOCAL
            ),
        )
        self.ack_subscription = node.create_subscription(
            PolicyActionAck, prefix + BASE + "action_ack", self.ack, 1
        )
        node.create_subscription(
            ActuatorPositionCommand,
            prefix + "/body/control/position",
            self.commands.append,
            observer_depth,
        )
        node.create_subscription(
            ActuatorPositionCommand,
            prefix + "/body/control/move/position",
            self.moves.append,
            1,
        )
        node.create_service(SupervisorJob, prefix + "/orin/supervisor/job", self.job)
        node.create_timer(0.02, self.feedback)

    def stop_foundation(self):
        assert self.foundation is not None
        self.executor.remove_node(self.foundation)
        self.foundation.destroy_node()
        self.foundation = None

    def start_foundation(self):
        prefix = self.prefix
        node = Node("shadow_foundation" if prefix else "fixture_foundation")
        self.foundation = node
        self.executor.add_node(node)
        self.body = node.create_publisher(
            BodyErrorState, prefix + "/body/state/error", LATCH
        )
        self.angles = node.create_publisher(
            BodyKinematicState, prefix + "/body/state/position", BEST
        )
        self.bounds = node.create_publisher(String, prefix + "/body/state/limits", 1)
        node.create_service(MotorCommand, prefix + "/body/control/motor", self.motor)
        node.create_service(
            RebootControllers, prefix + "/body/control/reboot_controllers", self.reboot
        )

    def update(self, m):
        self.status = m
        self.ticks.append(m.stamp.sec + m.stamp.nanosec * 1e-9)

    def ack(self, m):
        self.acks.append((m.session, m.sequence, m.forwarded))
        self.latencies.append(time.monotonic() - self.sent[m.sequence])

    def echo(self, m):
        self.probe = m.data

    def feedback(self):
        self.seq += 1
        self.link.publish(
            OrinHeartbeat(
                session=self.session,
                sequence=self.seq,
                probe_id=self.probe,
                policy_ready=True,
                policy_verified=True,
                preflight_passed=True,
            )
        )
        if self.foundation is None:
            return
        now = time.monotonic()
        for name, state in self.states.items():
            if state == 11 and now > self.homing_until[name]:
                self.states[name] = 1
        self.body.publish(
            BodyErrorState(
                actuators=[
                    ActuatorErrorState(
                        actuator_name=name,
                        axis_id=index,
                        heartbeat_available=True,
                        heartbeat_monotonic_seconds=time.monotonic(),
                        axis_state=self.states[name],
                        ready=self.states[name] == 8,
                    )
                    for index, name in enumerate(NAMES)
                ]
            )
        )
        self.angles.publish(
            BodyKinematicState(
                actuators=[
                    ActuatorKinematicState(
                        actuator_name=name, valid=True, position_degrees=degrees
                    )
                    for name, degrees in POSE.items()
                ]
            )
        )
        self.bounds.publish(String(data=json.dumps(dict.fromkeys(NAMES, (-10, 10)))))

    def motor(self, request, response):
        selected = tuple(request.actuator_names or NAMES)
        self.motors.append((request.operation, request.state, selected))
        for name in selected:
            assert name in self.states
            if request.operation in {"emergency", "idle"}:
                self.states[name] = 1
            if request.operation == "state":
                self.states[name] = request.state
                self.homing_until[name] = time.monotonic() + 0.2
        response.success = True
        return response

    def reboot(self, request, response):
        response.sent_boards = list(range(0, len(NAMES), 2))
        response.success = True
        return response

    def job(self, request, response):
        self.jobs.append(request.operation)
        response.success = True
        return response

    def send(self, seq, hold=False):
        command = ActuatorPositionCommand(
            actuator_names=NAMES if hold else NAMES[::-1],
            positions_degrees=list(POSE.values())
            if hold
            else [POSE[name] + 1 for name in reversed(NAMES)],
        )
        action = PolicyAction(
            session=self.session, sequence=seq, command=command, startup_hold=hold
        )
        action.stamp = self.node.get_clock().now().to_msg()
        self.sent[seq] = time.monotonic()
        self.actions.publish(action)


def exercise(node, root="", output=Path("/results/parity.json")):
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    peers = [Peer(node, p, executor) for p in (root, root + "/shadow")]

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.005)

    def wait(check, label, timeout=5.0):
        deadline = time.monotonic() + timeout
        while not all(check(p) for p in peers):
            if time.monotonic() > deadline:
                raise RuntimeError((
                    label,
                    [
                        (
                            p.prefix,
                            p.status.mode,
                            p.status.reason,
                            p.status.script,
                            p.status.script_error,
                            p.status.hardware_readiness_reason,
                            p.motors,
                            p.jobs,
                            p.acks,
                        )
                        for p in peers
                    ],
                ))
            spin(0.01)

    def call(path, kind, request, pending=False):
        clients = [node.create_client(kind, p.prefix + path) for p in peers]
        for c in clients:
            assert c.wait_for_service(timeout_sec=3.0), path
        futures = [c.call_async(request) for c in clients]
        return futures if pending else results(futures)

    def results(futures):
        wait(lambda _: all(f.done() for f in futures), "service replies")
        return [f.result() for f in futures]

    def compare(replies, success=True):
        assert replies[0] == replies[1], replies
        assert replies[0].success == success, replies

    def trigger(name):
        compare(call(BASE + name, Trigger, Trigger.Request()))

    def verify_graph():
        for peer in peers:
            namespace = peer.prefix or "/"
            for role, method in [
                ("client", "client"),
                ("service", "service"),
                ("subscription", "subscriber"),
                ("publisher", "publisher"),
            ]:
                endpoints = dict(
                    getattr(node, f"get_{method}_names_and_types_by_node")(
                        "rpi_supervisor", namespace
                    )
                )
                for topic, (expected, kind, qos) in ENDPOINTS.items():
                    if expected != role:
                        continue
                    path = peer.prefix + topic
                    assert endpoints.get(path) == [kind], (role, path, endpoints)
                    if isinstance(qos, list):
                        get_info = (
                            node.get_publishers_info_by_topic
                            if role == "publisher"
                            else node.get_subscriptions_info_by_topic
                        )
                        info = next(
                            i for i in get_info(path) if i.node_name == "rpi_supervisor"
                        )
                        policy = info.qos_profile
                        assert [policy.reliability.name, policy.durability.name] == qos[
                            1:
                        ], (path, policy)
        names = list(WIRE["rpi_parameters"])
        params = call(
            "/rpi_supervisor/get_parameters",
            PARAM.GetParameters,
            PARAM.GetParameters.Request(names=names),
        )
        for name, left, right in zip(
            names, params[0].values, params[1].values, strict=True
        ):
            assert left == right, (name, left, right)
            assert left.type != 0, name

    def parameter(value, accepted):
        req = PARAM.SetParameters.Request(
            parameters=[
                Parameter(
                    name="manual_drag_timeout",
                    value=ParameterValue(type=3, double_value=value),
                )
            ]
        )
        replies = call("/rpi_supervisor/set_parameters", PARAM.SetParameters, req)
        assert all(r.results[0].successful == accepted for r in replies), replies

    def action(seq, expected):
        for p in peers:
            p.send(seq, seq == 1)
        wait(lambda p: len(p.acks) >= seq, "ack")
        assert all(p.acks[-1] == ("new", seq, expected) for p in peers), [
            (
                p.prefix,
                p.acks[-1],
                p.status.mode,
                p.status.reason,
                time.monotonic() - p.status.health.sample_monotonic_seconds,
            )
            for p in peers
        ]

    wait(
        lambda p: (
            p.status.mode == "idle"
            and p.status.health.available
            and p.status.rtt_available
        ),
        "boot",
        10.0,
    )
    verify_graph()
    # Never deduce parity from two equal failures.
    assert all(p.status.stop_behavior == "idle_all" for p in peers)
    assert peers[0].status.available_scripts == peers[1].status.available_scripts

    def reject_manual(reason, *, client="negative", seq=1, axis="flk", target=5.0):
        request = ManualPosition.Request(
            client_id=client, sequence=seq, actuator_name=axis, position_degrees=target
        )
        replies = call(BASE + "manual_position", ManualPosition, request)
        compare(replies, False)
        assert replies[0].message == reason, replies

    invalid = "Invalid manual command identity"
    replay = "Manual command out of order"
    blocked = "manual control unavailable during policy or script"
    for name in ("unknown", "emergency"):
        replies = call(BASE + "script", RunScript, RunScript.Request(name=name))
        compare(replies, False)
        assert (
            replies[0].message == "Unknown script; emergency uses its dedicated service"
        )
    reject_manual(invalid, client="")
    reject_manual(invalid, client="a" * 129)
    reject_manual(invalid, seq=0)
    reject_manual(invalid, axis="")
    reject_manual("actuator feedback unavailable", axis="missing")
    reject_manual(replay, axis="missing")
    for seq, target in enumerate((-10.01, 10.01, math.nan, math.inf), 1):
        reason = (
            "manual target outside configured limits"
            if math.isfinite(target)
            else "manual values must be finite"
        )
        reject_manual(reason, seq=seq, target=target)
        reject_manual(replay, seq=seq)
    spin(0.08)
    assert all(
        not p.moves and not p.commands and p.status.mode == "idle" for p in peers
    )
    parameter(-1.0, False)
    manual = ManualPosition.Request(
        client_id="fixture", sequence=1, actuator_name="flk", position_degrees=5.0
    )
    compare(call(BASE + "manual_position", ManualPosition, manual))
    wait(lambda p: len(p.moves) == 1, "manual")
    compare(call(BASE + "manual_position", ManualPosition, manual), False)
    trigger("emergency")
    wait(lambda p: p.status.mode == "emergency" and not p.status.script, "manual stop")
    reject_manual(blocked, client="stopped")
    trigger("recover")
    wait(lambda p: p.status.mode == "idle", "manual recovery")
    reject_manual(replay, client="stopped")
    reject_manual(replay, client="fixture")
    spin(0.08)
    assert all(len(p.moves) == 1 and not p.commands for p in peers)
    compare(call(BASE + "script", RunScript, RunScript.Request(name="home")))
    wait(lambda p: p.status.mode == "holding" and p.status.hardware_ready, "home", 15.0)
    assert peers[0].motors == peers[1].motors
    assert [m for m in peers[0].motors if m[0] == "state"] == [
        ("state", state, (name,)) for state in (11, 8) for name in NAMES
    ]
    futures = call(BASE + "run", Trigger, Trigger.Request(), pending=True)
    wait(lambda p: "restart" in p.jobs, "policy restart")
    spin(0.08)
    for p in peers:
        p.session = "new"
    wait(lambda p: p.status.session == "new" and p.status.rtt_available, "new session")
    action(1, True)
    compare(results(futures))
    reject_manual(blocked, client="running")
    parameter(0.25, True)
    action(2, True)
    # Time a sustained action stream independently of discovery and services.
    count = int(os.environ.get("PARITY_SAMPLES", "100"))
    assert count >= 100
    for p in peers:
        p.ticks.clear()
        p.latencies.clear()
    start = time.monotonic()
    for index in range(count):
        spin(max(0.0, start + index * 0.02 - time.monotonic()))
        action(index + 3, True)
    timing = {}
    for p in peers:
        jitter = [abs(b - a - 0.02) * 1000 for a, b in pairwise(p.ticks)]
        assert len(jitter) >= count * 0.9
        assert len(p.latencies) == count
        timing[p.prefix.removeprefix(root) or "python"] = {
            f"{metric}_ms_p{percentile}": sorted(values)[
                math.ceil(percentile * len(values) / 100) - 1
            ]
            for metric, values in [
                ("action_rtt", [v * 1000 for v in p.latencies]),
                ("jitter", jitter),
            ]
            for percentile in [50, 95, 99]
        }
    node.get_logger().info(json.dumps(timing))
    trigger("emergency")
    action(count + 3, False)
    wait(lambda p: p.status.mode == "emergency" and not p.status.script, "stopped")
    trigger("recover")
    wait(lambda p: p.status.mode == "idle", "recovery")
    action(count + 4, False)
    reject_manual(replay, client="running")
    spin(0.08)
    assert all(len(p.moves) == 1 for p in peers)
    assert all(len(p.acks) == count + 4 for p in peers)
    assert peers[0].moves == peers[1].moves
    assert peers[0].commands == peers[1].commands
    assert len(peers[0].commands) == count + 2
    for i, command in enumerate(peers[0].commands):
        assert list(command.actuator_names) == (NAMES if i == 0 else NAMES[::-1])
        assert list(command.positions_degrees) == [
            POSE[name] + (0 if i == 0 else 1) for name in command.actuator_names
        ]
    assert peers[0].acks == peers[1].acks
    assert peers[0].motors == peers[1].motors
    compare(
        call(
            BASE + "reboot_controllers",
            RebootControllers,
            RebootControllers.Request(all_controllers=True),
        )
    )
    wait(lambda p: p.status.mode == "emergency" and not p.status.script, "reboot stop")
    trigger("recover")
    wait(lambda p: p.status.mode == "idle", "reboot recovery")
    compare(call(BASE + "script", RunScript, RunScript.Request(name="home")))
    wait(
        lambda p: p.status.mode == "holding" and p.status.hardware_ready,
        "restart home",
        15.0,
    )
    for p in peers:
        p.stop_foundation()
    wait(lambda p: p.status.mode == "emergency", "Foundation loss")
    assert all(
        p.status.reason == "Homing requires fresh Foundation state" for p in peers
    )
    for p in peers:
        p.start_foundation()
    wait(lambda p: not p.status.script, "Foundation restart")
    assert all(p.status.mode == "emergency" for p in peers)
    trigger("recover")
    wait(lambda p: p.status.mode == "idle", "explicit recovery after restart")
    assert peers[0].motors == peers[1].motors
    compare(call(BASE + "script", RunScript, RunScript.Request(name="shutdown")))
    wait(
        lambda p: (
            p.status.mode == "shutdown" and p.status.reason == "shutdown complete"
        ),
        "shutdown",
    )
    assert peers[0].motors == peers[1].motors
    report = {
        "axes": NAMES,
        "samples": count,
        "timing": timing,
        "acknowledgements": len(peers[0].acks),
        "motor_operations": peers[0].motors,
        "matched": True,
    }
    output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    node.get_logger().info(
        f"Matched {len(peers[0].acks)} acknowledgements, "
        f"{len(peers[0].motors)} motor operations and recovery"
    )


def main():
    if (
        not Path("/.dockerenv").exists()
        or os.environ.get("ROS_LOCALHOST_ONLY") != "1"
        or Path("/proc/net/route").read_text(encoding="utf-8").splitlines()[1:]
    ):
        raise RuntimeError("Requires isolated Docker loopback")
    if "--topics" in sys.argv:
        sys.stdout.write("\n".join(ENDPOINTS) + "\n")
        return
    rclpy.init()
    node = Node("phase_two_peer")
    try:
        exercise(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
