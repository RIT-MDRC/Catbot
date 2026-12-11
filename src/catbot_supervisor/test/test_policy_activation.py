"""Explicit retries recheck fresh source state; failures never substitute for it."""

import ast
import asyncio
import importlib.util
import sys
from concurrent.futures import Future as ConcurrentFuture
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock

import pytest


@pytest.fixture
def adapters(monkeypatch):
    root = Path(__file__).parents[1] / "catbot_supervisor"
    modules = {}
    for file in (root / "node.py", root / "orin.py"):
        for statement in ast.walk(ast.parse(file.read_text())):
            if not isinstance(statement, ast.ImportFrom):
                continue
            name = statement.module or ""
            if not name.startswith(
                ("rclpy", "rcl_interfaces", "catbot_interfaces", "std_msgs", "std_srvs")
            ):
                continue
            module = modules.setdefault(name, ModuleType(name))
            for symbol in statement.names:
                value = SimpleNamespace
                if name.endswith(".srv"):
                    value = SimpleNamespace(
                        Request=SimpleNamespace, Response=SimpleNamespace
                    )
                elif symbol.name == "Node":
                    value = object
                elif symbol.name == "Future":
                    value = asyncio.Future
                setattr(module, symbol.name, value)
    modules["rclpy"] = ModuleType("rclpy")
    for name, module in modules.items():
        monkeypatch.setitem(sys.modules, name, module)
    result = []
    for name in ("node", "orin"):
        spec = importlib.util.spec_from_file_location(
            "activation_" + name, root / (name + ".py")
        )
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        result.append(module)
    return result


def pi_for_enable(module):
    node = object.__new__(module.RpiSupervisor)
    node.policy_enable = None
    node.policy_startup_error = ""
    node.get_logger = Mock(return_value=Mock())
    node.manual = SimpleNamespace(active=lambda: False)
    node.runner = SimpleNamespace(active=False)
    node.gate = SimpleNamespace(
        mode=module.Mode.HOLDING, session="old", reason="holding", last_rejection=""
    )
    node.local_reason = lambda: ""
    node.stop_policy = Mock()
    node.jobs = SimpleNamespace(service_is_ready=lambda: True, call_async=Mock())
    node.names = ("axis_left", "knee")
    node.script_link_required = False
    node.orin_policy_ready = False
    node.orin_load_error = ""
    trajectory = ConcurrentFuture()
    trajectory.set_result(SimpleNamespace(success=True, message="sent"))
    node.motor = SimpleNamespace(
        service_is_ready=lambda: True, call_async=Mock(return_value=trajectory)
    )
    node.settings = SimpleNamespace(policy_startup_timeout_seconds=3)
    return node


def advance_past_trajectory(module, node):
    """Limits verified first; only then is the policy worker restarted."""
    node.update_policy_enable(module.time.monotonic())


def test_enable_rechecks_recovered_hardware_on_explicit_retry(adapters):
    module, _ = adapters

    async def exercise():
        node = pi_for_enable(module)
        node.local_reason = lambda: "axis_left not armed"
        result = await node.run(None, SimpleNamespace())
        assert not result.success and result.message == "axis_left not armed"
        node.jobs.call_async.assert_not_called()
        node.get_logger().error.assert_called_once_with(
            "Policy enable rejected: axis_left not armed"
        )
        node.local_reason = lambda: ""
        job = asyncio.Future()
        node.jobs.call_async.return_value = job
        retry = asyncio.create_task(node.run(None, SimpleNamespace()))
        await asyncio.sleep(0)
        node.jobs.call_async.assert_not_called()
        advance_past_trajectory(module, node)
        node.jobs.call_async.assert_called_once()
        assert not retry.done()
        node.finish_policy_enable(True, "running from current measured pose")
        assert (await retry).success

    asyncio.run(exercise())


def test_enable_restarts_even_an_existing_policy_and_waits_for_activation(adapters):
    module, _ = adapters

    async def exercise():
        node = pi_for_enable(module)
        job = asyncio.Future()
        node.jobs.call_async.return_value = job
        task = asyncio.create_task(node.run(None, SimpleNamespace()))
        await asyncio.sleep(0)
        motor_request = node.motor.call_async.call_args.args[0]
        assert motor_request.operation == "trajectory_default"
        assert motor_request.actuator_names == ["axis_left", "knee"]
        node.jobs.call_async.assert_not_called()
        advance_past_trajectory(module, node)
        request = node.jobs.call_async.call_args.args[0]
        assert request.name == "policy" and request.operation == "restart"
        assert node.gate.mode == module.Mode.BOOT
        assert not task.done()
        job.set_result(SimpleNamespace(success=True))
        node.update_policy_enable(module.time.monotonic())
        assert node.policy_enable["accepted"] and not task.done()
        node.finish_policy_enable(True, "running from measured hardware pose")
        result = await task
        assert result.success
        assert node.policy_enable is None

    asyncio.run(exercise())


@pytest.mark.parametrize("failure", ["service", "timeout", "hardware"])
def test_failed_enable_closes_forwarding_and_preserves_specific_reason(
    adapters, failure
):
    module, _ = adapters

    async def exercise():
        node = pi_for_enable(module)
        job = asyncio.Future()
        node.jobs.call_async.return_value = job
        task = asyncio.create_task(node.run(None, SimpleNamespace()))
        await asyncio.sleep(0)
        advance_past_trajectory(module, node)
        now = module.time.monotonic()
        if failure == "service":
            job.set_result(
                SimpleNamespace(success=False, message="knee outside policy range")
            )
        elif failure == "hardware":
            node.local_reason = lambda: "encoder stream stale: knee"
        else:
            now = node.policy_enable["deadline"]
        node.update_policy_enable(now)
        result = await task
        assert not result.success
        assert node.gate.mode == module.Mode.HOLDING
        node.get_logger().error.assert_called_once_with(
            "Policy enable failed: " + result.message
        )
        assert {
            "service": "outside policy range",
            "timeout": "timed out",
            "hardware": "encoder stream stale",
        }[failure] in result.message
        node.stop_policy.assert_called_once()

    asyncio.run(exercise())


def test_orin_rechecks_source_readiness_and_keeps_failure_only_as_history(
    adapters, monkeypatch, tmp_path
):
    import json

    import catbot_policy.startup

    _, module = adapters
    node = object.__new__(module.OrinSupervisor)
    node.simulation_mode = False
    node.pi_status_sample = None
    node.last_start_failure = None
    node.lease_timeout = 0.5
    node.boot_at = 0.0
    # No start-gate wait in this fixture: refusals surface immediately.
    node.start_wait_timeout = 0.0
    node.jobs = SimpleNamespace(validate_name=Mock())
    node.offline = SimpleNamespace(jobs=SimpleNamespace(commands={}))
    status = SimpleNamespace(
        hardware_ready=False,
        hardware_readiness_reason="knee not armed",
        actuator_positions=[],
        mode="holding",
        reason="holding",
        script="",
    )
    node.pi_status(status)
    rejected = node.job(
        SimpleNamespace(name="policy", operation="start"), SimpleNamespace()
    )
    assert not rejected.success and rejected.message == "knee not armed"
    assert node.last_start_failure["message"] == "knee not armed"
    assert node.last_start_failure["time_unix_seconds"] > 0
    assert node.pi_hardware_reason == "knee not armed"
    # A new authoritative message releases readiness, without clearing history.
    node.pi_status(SimpleNamespace(**{**vars(status), "hardware_ready": True}))
    (tmp_path / "policy.json").write_text(json.dumps({"policy_contract": {}}))
    mapping = tmp_path / "mapping.json"
    mapping.write_text("{}")
    node.policy_parameters = {
        "policy_bundle": str(tmp_path),
        "mapping_file": str(mapping),
        "robot_profile": "",
        "robot_calibration": "",
        "robot_description": "",
        "run_id": "",
        "checkpoint": "",
    }
    pose_check = Mock(return_value="")
    monkeypatch.setattr(catbot_policy.startup, "startup_pose_reason", pose_check)
    node.require_policy_start()
    pose_check.assert_called_once_with({}, {}, {})
    assert not node.pi_hardware_reason
    assert node.last_start_failure["message"] == "knee not armed"
    assert not status.hardware_ready


def test_orin_rejects_missing_stale_and_future_status_without_reusing_positions(
    adapters, monkeypatch
):
    _, module = adapters
    now = [100.0]
    monkeypatch.setattr(module.time, "monotonic", lambda: now[0])
    node = object.__new__(module.OrinSupervisor)
    node.simulation_mode = False
    node.pi_status_sample = None
    node.lease_timeout = 0.5
    # Boot grace long past at the fixture's clock: absence reads stale.
    node.boot_at = 0.0
    assert node.policy_start_reason() == "Pi hardware readiness stale"
    node.pi_status(
        SimpleNamespace(
            hardware_ready=True,
            hardware_readiness_reason="",
            mode="holding",
            reason="holding locally",
            script="",
            actuator_positions=[
                SimpleNamespace(actuator_name="knee", position_degrees=12.0, valid=True)
            ],
        )
    )
    assert node.pi_mode == "holding" and node.pi_positions == {"knee": 12.0}
    for instant in (100.6, 99.0):
        now[0] = instant
        assert node.policy_start_reason() == "Pi hardware readiness stale"
        assert node.pi_mode == "unknown" and node.pi_positions == {}


def test_start_service_transport_failure_leaves_a_clearable_closed_gate(adapters):
    module, _ = adapters
    node = pi_for_enable(module)
    node.motor.call_async.side_effect = OSError("Foundation transport failed")
    result = asyncio.run(node.run(None, SimpleNamespace()))
    assert not result.success and "transport failed" in result.message
    assert node.gate.mode == module.Mode.HOLDING
    assert node.policy_enable is None


def test_orin_reports_waiting_not_stale_before_first_status(adapters, monkeypatch):
    _, module = adapters
    now = [100.0]
    monkeypatch.setattr(module.time, "monotonic", lambda: now[0])
    node = object.__new__(module.OrinSupervisor)
    node.simulation_mode = False
    node.pi_status_sample = None
    node.lease_timeout = 0.5
    node.boot_at = 95.0
    expected = "Pi hardware readiness unavailable: waiting for first Pi status"
    assert node.policy_start_reason() == expected
    assert node.pi_hardware_reason == expected
    # Once the boot grace expires, never-received reads as stale again.
    now[0] = 111.0
    assert node.policy_start_reason() == "Pi hardware readiness stale"
    assert node.pi_hardware_reason == "Pi hardware readiness stale"


@pytest.mark.parametrize(
    "reason",
    [
        "Orin action stream stale",
        "Orin heartbeat lost",
        "Link or Foundation lost during script: Orin probe echo lost",
    ],
)
def test_pi_emergency_entry_honors_freshness_window(adapters, monkeypatch, reason):
    module, _ = adapters
    now = [100.0]
    monkeypatch.setattr(module.time, "monotonic", lambda: now[0])
    node = pi_for_enable(module)
    node.gate = module.ActionGate(freshness_window=1.0)
    node.gate.mode = module.Mode.RUNNING
    node.manual.targets = {"axis": 10.0}
    node.recovery_generation = 0
    node.heartbeat_recovery = Mock()
    node.hold_healthy = False
    node.emergency_steps = list
    node.runner.start = Mock()
    node.enter_emergency(reason)
    assert node.gate.mode == module.Mode.RUNNING
    node.stop_policy.assert_not_called()
    assert node.manual.targets
    now[0] += 0.99
    node.enter_emergency(reason)
    node.stop_policy.assert_not_called()
    now[0] += 0.02
    node.enter_emergency(reason)
    assert node.gate.mode == module.Mode.EMERGENCY
    node.stop_policy.assert_called_once()
    assert not node.manual.targets


def test_pi_hardware_fault_never_waits_for_freshness_window(adapters):
    module, _ = adapters
    node = pi_for_enable(module)
    node.gate = module.ActionGate(freshness_window=1.0)
    node.gate.mode = module.Mode.RUNNING
    node.manual.targets = {"axis": 10.0}
    node.recovery_generation = 0
    node.heartbeat_recovery = Mock()
    node.hold_healthy = False
    node.emergency_steps = list
    node.runner.start = Mock()
    node.enter_emergency("Foundation actuator fault: axis")
    assert node.gate.mode == module.Mode.EMERGENCY
    node.stop_policy.assert_called_once()


@pytest.mark.parametrize(
    "reason", ["waiting for first Orin heartbeat", "waiting for first Orin probe echo"]
)
def test_pi_boot_waiting_does_not_become_a_false_emergency(adapters, reason):
    module, _ = adapters
    node = pi_for_enable(module)
    node.enter_emergency(reason)
    assert node.gate.mode == module.Mode.HOLDING
    node.stop_policy.assert_not_called()


def test_enable_trajectory_failure_never_starts_worker_and_surfaces_reason(adapters):
    module, _ = adapters

    async def exercise():
        node = pi_for_enable(module)
        trajectory = ConcurrentFuture()
        trajectory.set_result(
            SimpleNamespace(success=False, message="Send failed: knee")
        )
        node.motor.call_async.return_value = trajectory
        task = asyncio.create_task(node.run(None, SimpleNamespace()))
        await asyncio.sleep(0)
        node.update_policy_enable(module.time.monotonic())
        result = await task
        assert not result.success
        assert (
            "Profile trap-traj limits not verified: Send failed: knee" in result.message
        )
        node.jobs.call_async.assert_not_called()
        assert node.gate.mode == module.Mode.HOLDING
        node.stop_policy.assert_called_once()

    asyncio.run(exercise())


@pytest.mark.parametrize("failure", ["send", "exception"])
def test_profile_limit_failure_prevents_worker_start_and_surfaces_in_status(
    adapters, failure
):
    module, _ = adapters

    async def exercise():
        node = pi_for_enable(module)
        profile = asyncio.Future()
        node.motor.call_async.side_effect = None
        node.motor.call_async.return_value = profile
        task = asyncio.create_task(node.run(None, SimpleNamespace()))
        await asyncio.sleep(0)
        node.update_policy_enable(module.time.monotonic())
        node.jobs.call_async.assert_not_called()
        if failure == "send":
            profile.set_result(
                SimpleNamespace(success=False, message="Send failed: knee")
            )
        else:
            profile.set_exception(RuntimeError("Foundation disconnected"))
        node.update_policy_enable(module.time.monotonic())
        result = await task
        assert not result.success
        assert node.policy_startup_error == result.message
        assert node.gate.mode == module.Mode.HOLDING
        node.jobs.call_async.assert_not_called()
        node.stop_policy.assert_called_once()

    asyncio.run(exercise())
