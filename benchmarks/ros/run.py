"""Run each child against the same local ROS driver."""

import argparse
import json
import os
import subprocess
import sys
import tempfile
import uuid
from collections.abc import Callable
from importlib import import_module
from pathlib import Path
from time import monotonic_ns as now

import rclpy
from metrics import DEFINITIONS, PERIOD_NS, next_deadline, summarize, trace_delivery
from peer import (
    BEST,
    EVERY,
    LATCHED,
    PREFIX,
    PolicyAction,
    PolicyActionAck,
    Reply,
    RunScript,
    echo,
)
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile

SetParameters = import_module("rcl_interfaces.srv").SetParameters
get_message = import_module("rosidl_runtime_py.utilities").get_message
Parameter = get_message("rcl_interfaces/msg/Parameter")
ParameterValue = get_message("rcl_interfaces/msg/ParameterValue")
ParameterType = get_message("rcl_interfaces/msg/ParameterType")


class Driver(Node):
    def __init__(self) -> None:
        super().__init__("probe_driver")
        self.runner = SingleThreadedExecutor()
        self.runner.add_node(self)


def resources(pid: int) -> tuple[float, float]:
    fields = (
        Path(f"/proc/{pid}/stat").read_text(encoding="utf-8").rsplit(")", 1)[1].split()
    )
    return (int(fields[11]) + int(fields[12])) / os.sysconf("SC_CLK_TCK"), int(
        fields[21]
    ) * os.sysconf("SC_PAGE_SIZE") / 2**20


def configure(
    node: Driver,
    child: subprocess.Popen,
    locals_ready: Callable[[], bool],
    data: dict,
    levels: list,
) -> Callable[[int], bool]:
    params = node.create_client(SetParameters, PREFIX + "set_parameters")

    def wait(predicate: Callable[[], bool]) -> None:
        deadline = now() + 10**10
        while not predicate():
            if child.poll() is not None or now() > deadline:
                raise RuntimeError("child exited or ROS timeout")
            node.runner.spin_once(timeout_sec=0.02)

    wait(lambda: params.service_is_ready() and locals_ready())

    def set_level(value: int) -> bool:
        future = params.call_async(
            SetParameters.Request(
                parameters=[
                    Parameter(
                        name="level",
                        value=ParameterValue(
                            type=ParameterType.PARAMETER_INTEGER,
                            integer_value=value,
                        ),
                    )
                ]
            )
        )
        wait(future.done)
        response = future.result()
        if response is None:
            raise RuntimeError("missing parameter response")
        return response.results[0].successful

    data["parameter_results"] = {
        "invalid_rejected": not set_level(-1),
        "valid_accepted": set_level(1),
        "observed_levels": levels,
    }
    data["checks"]["parameter"] = all(
        data["parameter_results"][k] for k in ("invalid_rejected", "valid_accepted")
    )
    wait(lambda: levels == [1])
    data["ready_ms"] = (now() - data["launch_ns"]) / 1e6

    return set_level


def window(
    node: Driver,
    data: dict,
    duration: int,
    send: Callable[[int], int],
    active: bool,
) -> None:
    seq = 0 if active else 1_000_000_000
    cpu, _ = resources(data["pid"])
    start = now()
    due = start
    end = start + duration * 10**9
    while (current := now()) < end:
        if current >= due:
            sent = send(seq)
            if active and seq % EVERY == 0:
                data["rss_mib"].append(resources(data["pid"])[1])
            seq += 1
            due = next_deadline(due, sent)
        node.runner.spin_once(timeout_sec=max(0, min(end, due) - now()) / 1e9)
    data["cpu_percent"] = (
        100 * (resources(data["pid"])[0] - cpu) / ((now() - start) / 1e9)
    )


def exercise(
    node: Driver, child: subprocess.Popen, data: dict, args: argparse.Namespace
) -> None:
    session = uuid.uuid4().hex
    active = False

    def peer(req: RunScript.Request, res: RunScript.Response) -> RunScript.Response:
        if active:
            data["peer"].append(int(req.name))
        return echo(req, res)

    def tick(msg: PolicyAction) -> None:
        if active:
            data["ticks"].append([int(msg.session), msg.sequence])

    def ack(msg: PolicyActionAck) -> None:
        seq = msg.sequence
        if msg.session != session or not msg.forwarded or seq in data["action"]:
            raise RuntimeError("invalid acknowledgement")
        if seq in data["sent"]:
            data["action"][seq] = now() - data["sent"][seq]

    node.create_service(RunScript, PREFIX + "peer", peer)
    ticks = QoSProfile(depth=args.receive_depth, reliability=BEST.reliability)
    node.create_subscription(PolicyAction, PREFIX + "tick", tick, ticks)
    node.create_subscription(PolicyActionAck, PREFIX + "ack", ack, args.receive_depth)
    pub = node.create_publisher(PolicyAction, PREFIX + "action", 1)
    client = node.create_client(RunScript, PREFIX + "echo")

    levels = []
    node.create_subscription(
        PolicyActionAck, PREFIX + "status", lambda m: levels.append(m.sequence), LATCHED
    )

    set_level = configure(
        node,
        child,
        locals_ready=lambda: (
            client.service_is_ready() and pub.get_subscription_count() > 0
        ),
        data=data,
        levels=levels,
    )

    def send(seq: int) -> int:
        msg = PolicyAction(sequence=seq, session=session)
        msg.command.actuator_names = [f"axis{i}" for i in range(12)]
        msg.command.positions_degrees = [float(seq)] * 12
        sent = now()
        if active:
            data["sent"][seq] = sent
        pub.publish(msg)
        if seq % EVERY == 0:
            measured = active
            if measured:
                data["calls"][seq] = now()
            future = client.call_async(RunScript.Request(name=str(seq)))

            def received(result: Reply) -> None:
                reply = result.result()
                if reply is None or not reply.success or reply.message != str(seq):
                    raise RuntimeError("wrong service reply")
                if measured:
                    data["service"][seq] = now() - data["calls"][seq]

            future.add_done_callback(received)
        return sent

    window(node, data, args.warmup, send, False)
    active = True
    window(node, data, args.seconds, send, True)
    active = False
    finish(node, child, set_level, data)


def finish(
    node: Driver, child: subprocess.Popen, set_level: Callable[[int], bool], data: dict
) -> None:
    drain = now() + 500_000_000
    while now() < drain:
        node.runner.spin_once(timeout_sec=0.01)
    # Stop via the validated parameter. A normal exit is also required.
    stopped = set_level(2)
    data["exit_code"] = child.wait(timeout=5)
    data["checks"]["shutdown"] = stopped and data["exit_code"] == 0


def run(label: str, args: argparse.Namespace, report: dict) -> None:
    data: dict = {k: [] for k in ("ticks", "rss_mib", "peer", "verified")}
    data.update({k: {} for k in ("action", "service", "sent", "calls", "checks")})
    data["expected"] = args.seconds * 10**9 // PERIOD_NS
    report[label] = data
    node = Driver()
    log = Path("results") / (label + ".log")
    try:
        with tempfile.TemporaryFile(mode="w+", encoding="utf-8") as output:
            data["launch_ns"] = now()
            process = (
                subprocess.Popen(["/usr/bin/python3", "peer.py"], stdout=output)
                if label == "python"
                else subprocess.Popen(
                    [
                        "./install/catbot_rust_probe/lib/catbot_rust_probe/catbot_rust_probe"
                    ],
                    stdout=output,
                )
            )
            with process as child:
                try:
                    data["pid"] = child.pid
                    exercise(node, child, data, args)
                finally:
                    child.kill()
                    output.seek(0)
                    log.write_text(output.read(), encoding="utf-8")
        data["delivery"] = trace_delivery(data, log.read_text().splitlines())
        data["verified"] = [
            int(line.split()[1])
            for line in log.read_text(encoding="utf-8").splitlines()
            if line.startswith("verified ") and int(line.split()[1]) in data["peer"]
        ]
        data["summary"] = summarize(data)
    finally:
        node.runner.shutdown()
        node.destroy_node()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--seconds", type=int, default=60)
    parser.add_argument("--warmup", type=int, default=5)
    parser.add_argument("--receive-depth", type=int, choices=(1, 10), default=1)
    args = parser.parse_args()
    if args.seconds < 1 or args.warmup < 0:
        parser.error("seconds >=1 and warmup >=0 required")
    report = {"definitions": DEFINITIONS, "settings": vars(args), "pass": False}
    path = Path("results/report.json")
    report["environment"] = Path("results/environment.txt").read_text(encoding="utf-8")
    rclpy.init(args=[])
    try:
        run("python", args, report)
        run("rust", args, report)
        py = report["python"]["summary"]
        rs = report["rust"]["summary"]
        report["pass"] = py["pass"] and rs["pass"]
        sys.stdout.write(
            f"{'metric':28} {'python':>14} {'rust':>14} {'rust-python':>14}\n"
        )
        report["comparison"] = {}
        for key in sorted(py.keys() | rs.keys()):
            a, b = py.get(key), rs.get(key)
            delta = b - a if key != "pass" and None not in (a, b) else None
            report["comparison"][key] = delta
            sys.stdout.write(f"{key:28} {a!s:>14} {b!s:>14} {delta!s:>14}\n")
    finally:
        if sys.exc_info()[1] is not None:
            report["error"] = str(sys.exc_info()[1])
            report["pass"] = False
        path.write_text(
            json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8"
        )
        rclpy.shutdown()
    sys.stdout.write(("PASS " if report["pass"] else "FAIL ") + str(path) + "\n")
    return 0 if report["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
