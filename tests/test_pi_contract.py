"""Check ROS declarations and replay deterministic Pi gate events."""

import ast
import json

from catbot_supervisor.core import ActionGate, Limits, Mode
from catbot_supervisor_pi.rpi_configuration import RPI_DEFAULTS
from foundation.configuration import FOUNDATION_DEFAULTS, profile_hardware
from mapping_fixture import profile_values

from catbot_description import load_profile, profile_hash
from tests.paths import PROJECT_ROOT_DIR

HEARTBEAT_LOG = "~/.local/state/catbot/heartbeat/heartbeat.jsonl"
FIXTURE = PROJECT_ROOT_DIR / "tests/fixtures/contract.json"
SOURCES = {
    "rpi_supervisor": "src/catbot_supervisor_pi/catbot_supervisor_pi/node.py",
    "foundation_node": "src/foundation/foundation/main.py",
}


def qos(expr, variables):
    if isinstance(expr, ast.Name):
        expr = variables[expr.id]
    if isinstance(expr, ast.Constant):
        return [expr.value, "RELIABLE", "VOLATILE"]
    fields = {kw.arg: ast.unparse(kw.value).split(".")[-1] for kw in expr.keywords}
    assert fields.get("history", "KEEP_LAST") == "KEEP_LAST"
    return [
        int(fields["depth"]),
        fields.get("reliability", "RELIABLE"),
        fields.get("durability", "VOLATILE"),
    ]


def endpoints(tree):
    variables = {}
    types = {}
    services = {}
    for item in ast.walk(tree):
        if isinstance(item, ast.ImportFrom) and item.module:
            for alias in item.names:
                types[alias.asname or alias.name] = (
                    item.module.replace(".", "/") + "/" + alias.name
                )
        if isinstance(item, ast.Assign) and isinstance(item.targets[0], ast.Name):
            variables[item.targets[0].id] = item.value
        if isinstance(item, ast.For) and isinstance(item.iter, ast.Tuple):
            for call in ast.walk(item):
                if (
                    isinstance(call, ast.Call)
                    and ast.unparse(call.func) == "self.create_service"
                ):
                    suffixes = []
                    for pair in item.iter.elts:
                        assert isinstance(pair, ast.Tuple)
                        suffixes.append(ast.literal_eval(pair.elts[0]))
                    services[call] = suffixes
    result = {}
    for call in ast.walk(tree):
        if not isinstance(call, ast.Call):
            continue
        kind = ast.unparse(call.func).removeprefix("self.create_")
        if kind not in {"publisher", "subscription", "service", "client"}:
            continue
        msg, path = call.args[:2]
        assert isinstance(msg, ast.Name)
        if call in services:
            assert isinstance(path, ast.BinOp)
            assert isinstance(path.op, ast.Add)
            paths = [ast.literal_eval(path.left) + suffix for suffix in services[call]]
        else:
            paths = [ast.literal_eval(path)]
        if kind in {"service", "client"}:
            assert all(kw.arg != "qos_profile" for kw in call.keywords)
            policy = "services_default"
        else:
            policy = qos(call.args[-1], variables)
        for name in paths:
            assert name not in result
            result[name] = [kind, types[msg.id], policy]
    return dict(sorted(result.items()))


def status_literals(tree):
    values = set()
    for item in ast.walk(tree):
        if isinstance(item, ast.Call) and ast.unparse(item.func).split(".")[-1] in {
            "trip",
            "_wait",
            "emergency",
            "status_string",
        }:
            values.update(
                child.value
                for child in ast.walk(item)
                if isinstance(child, ast.Constant) and isinstance(child.value, str)
            )
        if isinstance(item, ast.Assign) and any(
            (ast.unparse(t).endswith(".reason") or ast.unparse(t) == "rejection")
            for t in item.targets
        ):
            values.update(
                child.value
                for child in ast.walk(item.value)
                if isinstance(child, ast.Constant) and isinstance(child.value, str)
            )
    return sorted(values)


def declared_parameters(tree):
    return sorted(
        [ast.unparse(call.args[0]), ast.unparse(call.args[1])]
        for call in ast.walk(tree)
        if isinstance(call, ast.Call)
        and ast.unparse(call.func) in {"param", "self.declare_parameter"}
    )


def contract():
    nodes = {}
    declarations = {}
    statuses = {}
    for name, source in SOURCES.items():
        tree = ast.parse((PROJECT_ROOT_DIR / source).read_text())
        nodes[name] = endpoints(tree)
        declarations[name] = declared_parameters(tree)
        statuses[name] = status_literals(tree)
    core = PROJECT_ROOT_DIR / "src/catbot_supervisor/catbot_supervisor/core.py"
    statuses["gate"] = status_literals(ast.parse(core.read_text()))
    definitions = {}
    for folder in ("msg", "srv"):
        for path in sorted(
            (PROJECT_ROOT_DIR / "src/catbot_interfaces" / folder).glob(f"*.{folder}")
        ):
            definitions[f"{folder}/{path.stem}"] = [
                line.partition("#")[0].strip()
                for line in path.read_text().splitlines()
                if line.partition("#")[0].strip()
            ]
    return {
        "endpoints": nodes,
        "parameter_declarations": declarations,
        "status_literals": statuses,
        "definitions": definitions,
        "modes": [mode.value for mode in Mode],
        "rpi_parameters": {
            **RPI_DEFAULTS,
            "network_interface": "eth0",
            "foundation_pid": 0,
            "actuator_names": [""],
            "actuator_axis_ids": "range(len(actuator_names))",
            "controller_reboot_axes": "axis & ~1 for each configured axis",
        },
        "foundation_parameters": {
            **FOUNDATION_DEFAULTS,
            "hardware_config_file": "",
            "robot_description": "",
            "heartbeat_diagnostic_log": HEARTBEAT_LOG,
            "{axis_or_group}.speed_motor_turns_s": "retained profile speed",
            "{axis_or_group}.accel_motor_turns_s2": "retained profile acceleration",
        },
    }


def replay(events, *, include_ack=False, limits=None):
    gate = ActionGate(limits)

    def ready():
        gate.mode = Mode.READY

    operations = {
        "ready": ready,
        "start": gate.start,
        "probe": gate.probe,
        "heartbeat": gate.heartbeat,
        "action": gate.action,
        "check": gate.check,
        "emergency": gate.emergency,
        "recover": gate.recover,
    }
    for method, args in events:
        result = operations[method](*args)
        if include_ack and method == "action":
            result = [args[0], args[1], result]
        yield [result, gate.mode.value, gate.reason, gate.last_rejection]


def test_pi_contract():
    frozen = json.loads(FIXTURE.read_text())["pi_ros"]
    assert contract() == frozen["wire"]
    for trace in frozen["traces"]:
        for index, (expected, actual) in enumerate(
            zip(trace["outputs"], replay(trace["inputs"]), strict=True)
        ):
            assert expected == actual, (trace["name"], index, trace["inputs"][index])


def test_profile_projection_matches_pi_motor_format():
    legacy = json.loads(
        (PROJECT_ROOT_DIR / "src/foundation/foundation/pinconfig.json").read_text()
    )
    profile = load_profile(profile_values())
    before = profile_hash(profile)
    hardware = profile_hardware({"can_bus": {"fixture_bus": {}}}, profile)
    assert isinstance(profile["joints"], dict)
    assert isinstance(hardware["odrive_motor"], dict)
    for joint in profile["joints"].values():
        motor = hardware["odrive_motor"][joint["actuator_name"]]
        assert motor["axis_id"] == joint["mc"]["axisID"]
        assert "axisID" not in motor
    assert all("axis_id" in motor for motor in legacy["odrive_motor"].values())
    assert profile_hash(profile) == before


def test_gate_boundary_replay():
    traces = json.loads(FIXTURE.with_name("pi-boundaries.json").read_text())
    assert len(traces) == 27
    for trace in traces:
        limits = Limits(max_rtt=trace.get("max_rtt", Limits().max_rtt))
        actual = list(replay(trace["inputs"], include_ack=True, limits=limits))
        assert actual == trace["outputs"], trace["name"]
