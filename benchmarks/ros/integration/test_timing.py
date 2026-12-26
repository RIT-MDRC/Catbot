"""Single-backend latency run for pi-parity.sh on a spare host."""

import json
import os
import time
from itertools import pairwise
from pathlib import Path

from metrics import PERIOD_NS, SUPERVISOR_WARMUP, distribution, next_deadline
from test_supervisor_parity import (
    BASE,
    Node,
    Peer,
    PolicyActionAck,
    RunScript,
    SingleThreadedExecutor,
    Trigger,
    rclpy,
)


def measure(node, root):
    runner = SingleThreadedExecutor()
    runner.add_node(node)
    # Buffer only the test observer while the policy executor awaits its ACK.
    peer = Peer(node, root, runner, observer_depth=10)

    def until(check, timeout=10):
        deadline = time.monotonic() + timeout
        while not check():
            if time.monotonic() > deadline:
                raise TimeoutError((peer.status.mode, peer.status.reason, peer.jobs))
            runner.spin_once(timeout_sec=0.005)

    def request(name, kind, message):
        client = node.create_client(kind, root + BASE + name)
        assert client.wait_for_service(timeout_sec=3)
        return client.call_async(message)

    until(
        lambda: (
            peer.status.mode == "idle"
            and peer.status.rtt_available
            and peer.status.health.available
        )
    )
    home = request("script", RunScript, RunScript.Request(name="home"))
    until(home.done)
    assert home.result().success
    until(lambda: peer.status.mode == "holding" and peer.status.hardware_ready)
    enable = request("run", Trigger, Trigger.Request())
    until(lambda: "restart" in peer.jobs)
    restart = time.monotonic()
    until(lambda: time.monotonic() - restart > 0.08)
    peer.session = "new"
    until(lambda: peer.status.session == "new" and peer.status.rtt_available)
    peer.send(1, True)
    until(lambda: enable.done() and bool(peer.acks))
    assert enable.result().success
    assert peer.acks == [("new", 1, True)]

    # The policy process only receives acknowledgements. Drain this subscription
    # independently of the synthetic Foundation and telemetry callbacks.
    node.destroy_subscription(peer.ack_subscription)
    policy = Node("timing_policy", namespace=root)
    replies = SingleThreadedExecutor()
    replies.add_node(policy)
    received = []

    def ack(msg):
        received.append((time.monotonic_ns(), msg.session, msg.sequence, msg.forwarded))

    policy.create_subscription(PolicyActionAck, root + BASE + "action_ack", ack, 1)
    until(lambda: policy.count_publishers(root + BASE + "action_ack") > 0)
    due = time.monotonic_ns()
    count = int(os.environ["PARITY_SAMPLES"])
    assert count >= 100
    latencies = []
    warmup = SUPERVISOR_WARMUP
    for index in range(warmup + count):
        while (remaining := due - time.monotonic_ns()) > 0:
            runner.spin_once(timeout_sec=remaining / 1e9)
        if index == warmup:
            peer.ticks.clear()
        seq = index + 2
        peer.send(seq)
        sent = round(peer.sent[seq] * 1e9)
        due = next_deadline(due, sent)
        while len(received) <= index:
            replies.spin_once(timeout_sec=0.05)
            if time.monotonic_ns() - sent > 250_000_000:
                raise TimeoutError(f"Missing acknowledgement {seq}")
        when, session, number, forwarded = received[index]
        assert (session, number, forwarded) == ("new", seq, True)
        if index >= warmup:
            latencies.append(when - sent)
    ticks = peer.ticks.copy()
    until(lambda: len(peer.commands) >= warmup + count + 1, timeout=0.3)
    assert len(peer.commands) == warmup + count + 1
    stop = request("emergency", Trigger, Trigger.Request())
    until(stop.done)
    assert stop.result().success
    until(lambda: peer.status.mode == "emergency")
    policy.destroy_node()
    jitter = [abs(round((b - a) * 1e9) - PERIOD_NS) for a, b in pairwise(ticks)]
    assert len(jitter) >= count * 0.9
    return {
        "actions": len(latencies),
        "ticks": len(jitter) + 1,
        "commands": len(peer.commands),
        "backend": os.environ["BENCH_BACKEND"],
        **{
            f"{label}_ms_{stat}": value
            for label, values in [("action_rtt", latencies), ("jitter", jitter)]
            for stat, value in distribution(values).items()
        },
    }


if __name__ == "__main__":
    namespace = os.environ["PARITY_NAMESPACE"]
    if not namespace.startswith("/bench_") or os.environ["ROS_LOCALHOST_ONLY"] != "1":
        raise RuntimeError("Requires a private localhost namespace")
    rclpy.init()
    parent = Node("timing_peer", namespace=namespace)
    try:
        data = measure(parent, namespace)
        Path(os.environ["PARITY_OUTPUT"]).write_text(
            json.dumps(data, indent=2) + "\n", encoding="utf-8"
        )
        parent.get_logger().info(json.dumps(data))
    finally:
        parent.destroy_node()
        rclpy.shutdown()
