"""Micro-benchmarks for the supervisor freshness hot paths.

Exercises the call patterns the Pi and Orin supervisors run every
tick: ActionGate check/action/heartbeat on the Pi (50 Hz), and the
Orin-side pure derivations (policy_lifecycle, pi_link_status, clock
verdict/status) plus the policy node's tick/poll step path.

Usage: python3 bench_supervisor_freshness.py [source-root]
    source-root is a Catbot checkout (default: the repository this
    script lives in). Point it at another checkout to compare trees.

Prints microseconds per call (best of 5 timeit repeats). Compare the
totals against the 20 ms control period: even the most expensive
single path should be a small fraction of one tick.
"""

import importlib.util
import queue
import sys
import timeit
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock

ROOT = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else Path(__file__).parents[1]
for package in ("catbot_supervisor", "catbot_policy", "catbot_description"):
    sys.path.insert(0, str(ROOT / "src" / package))

from catbot_supervisor.core import ActionGate, Limits, Mode
from catbot_supervisor.preflight import (
    ClockMonitor,
    pi_link_status,
    policy_lifecycle,
)

REPEAT = 5


def bench(name, loop, number):
    best = min(timeit.repeat(loop, repeat=REPEAT, number=number))
    print(f"{name:28s} {best / number * 1e6:9.2f} us/call  (n={number})")


def healthy_gate():
    gate = ActionGate(Limits())
    probe = gate.probe(10.0)
    gate.heartbeat("session", 1, False, probe, 10.01)
    gate.mode = Mode.RUNNING
    gate.action("session", 1, 100.0, 100.01, 10.02, ["flk"], [1.0])
    return gate


def gate_check():
    gate = healthy_gate()
    state = {"now": 10.02}

    def loop():
        state["now"] += 0.02
        now = state["now"]
        gate.heartbeat_at = gate.probe_at = gate.action_at = now
        gate.check(now)

    return loop


def gate_action():
    gate = healthy_gate()
    state = {"now": 10.02, "sequence": 1, "stamp": 100.0}

    def loop():
        state["now"] += 0.02
        state["sequence"] += 1
        state["stamp"] += 0.02
        now = state["now"]
        gate.heartbeat_at = gate.probe_at = now
        gate.action(
            "session",
            state["sequence"],
            state["stamp"],
            state["stamp"] + 0.01,
            now,
            ["flk"],
            [1.0],
        )

    return loop


def gate_heartbeat():
    gate = healthy_gate()
    state = {"now": 10.02, "sequence": 1}

    def loop():
        state["now"] += 0.05
        state["sequence"] += 1
        probe = gate.probe(state["now"])
        gate.heartbeat("session", state["sequence"], False, probe, state["now"])

    return loop


def lifecycle():
    def loop():
        policy_lifecycle(
            present=True,
            stopping=False,
            pending=False,
            error="",
            ready=True,
            action_at=10.0,
            started_at=9.0,
            ready_at=9.5,
            now=10.1,
            timeout=0.5,
        )

    return loop


def link_status():
    return lambda: pi_link_status(10.0, 10.1, 1.0)


def clock_status():
    monitor = ClockMonitor()
    monitor.sent(1, 100.0, 10.0)
    monitor.reply(1, 100.0, 100.01, 100.02, 100.03, 10.01)

    def loop():
        monitor.verdict(10.02)
        monitor.status(10.02)

    return loop


def policy_step():
    """Drive the policy adapter's tick+poll per step with stubbed ROS."""
    modules = {
        "rclpy": {},
        "rclpy.node": {"Node": object},
        "rclpy.qos": dict.fromkeys(
            ("DurabilityPolicy", "QoSProfile", "ReliabilityPolicy"), Mock()
        ),
        "geometry_msgs.msg": {"Twist": object},
        "std_msgs.msg": {"String": object},
        "catbot_interfaces.msg": {
            "ActuatorPositionCommand": SimpleNamespace,
            "PolicyAction": SimpleNamespace,
            "PolicyActionAck": object,
            "PolicyReady": SimpleNamespace,
            "PolicyFeedback": object,
            "PolicyMetrics": SimpleNamespace,
        },
    }
    saved = {}
    for name, attrs in modules.items():
        saved[name] = sys.modules.get(name)
        module = ModuleType(name)
        module.__dict__.update(attrs)
        sys.modules[name] = module
    try:
        path = ROOT / "src/catbot_policy/catbot_policy/node.py"
        spec = importlib.util.spec_from_file_location("bench_policy_node", path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    finally:
        for name, previous in saved.items():
            if previous is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = previous
    names = [f"joint_{index}" for index in range(12)]
    clock = {"now": 100.0}
    module.time.monotonic = lambda: clock["now"]
    node = SimpleNamespace(
        last_tick=None,
        last_step_started=float("-inf"),
        startup_activation_rate=None,
        pending=None,
        contract_ready=True,
        feedback={"joint_positions": []},
        received=100.0,
        feedback_timeout=0.25,
        command=[0.0, 0.0, 0.0],
        command_received=100.0,
        command_timeout=0.5,
        epoch=0,
        sequence=0,
        missed=0,
        busy_ticks=0,
        dt=0.02,
        worker=SimpleNamespace(send=Mock(), events=queue.Queue()),
        worker_timeout=2.0,
        gate_pending={},
        mapping={
            "actuator_names": names,
            "minimum_degrees": [-180.0] * 12,
            "maximum_degrees": [180.0] * 12,
        },
        supervised=True,
        action_session="session",
        action_sequence=0,
        publisher=Mock(),
        startup_hold=False,
        startup_sequences=set(),
        discarded=0,
        published=0,
        samples=[],
        worker_cpu=None,
        worker_rss=None,
        # poll()'s done branch calls self.tick() to chain the next step;
        # the bench drives tick() explicitly instead.
        tick=Mock(),
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(to_msg=lambda: "stamp")
        ),
        get_logger=lambda: Mock(),
    )

    def loop():
        clock["now"] += 0.02
        node.received = clock["now"]
        # Force the control-period gate open: the bench measures the
        # step path itself, not the 20 ms cadence wait.
        node.last_step_started = float("-inf")
        module.PolicyNode.tick(node)
        node.worker.events.put(
            {
                "type": "action",
                "id": node.pending["id"],
                "actuator_names": names,
                "positions_degrees": [0.0] * 12,
                "inference_seconds": 0.001,
            }
        )
        module.PolicyNode.poll(node)
        # Simulate the worker's done event so the next tick can start.
        node.worker.events.put(
            {"type": "done", "id": node.pending["id"], "published": True}
        )
        module.PolicyNode.poll(node)

    return loop


def main():
    print(f"source root: {ROOT}")
    bench("gate.check (healthy)", gate_check(), 20000)
    bench("gate.action (accept)", gate_action(), 20000)
    bench("gate.heartbeat (+check)", gate_heartbeat(), 20000)
    bench("policy_lifecycle (active)", lifecycle(), 20000)
    bench("pi_link_status (connected)", link_status(), 20000)
    bench("clock verdict+status", clock_status(), 20000)
    bench("policy tick+poll (step)", policy_step(), 5000)


if __name__ == "__main__":
    main()
