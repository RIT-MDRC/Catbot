"""Service ordering and failure latching with ROS boundaries doubled."""

import ast
import asyncio
import importlib.util
import sys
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
    node.manual = SimpleNamespace(active=lambda: False)
    node.runner = SimpleNamespace(active=False)
    node.gate = SimpleNamespace(
        mode=module.Mode.HOLDING, session="old", reason="holding", last_rejection=""
    )
    node.local_reason = lambda: ""
    node.stop_policy = Mock()
    node.jobs = SimpleNamespace(service_is_ready=lambda: True, call_async=Mock())
    node.settings = SimpleNamespace(policy_startup_timeout_seconds=3)
    return node


def test_enable_rejects_immediately_latches_reason_and_does_not_start_worker(adapters):
    module, _ = adapters
    node = pi_for_enable(module)
    node.local_reason = lambda: "axis_left not armed"
    result = asyncio.run(node.run(None, SimpleNamespace()))
    assert not result.success and result.message == "axis_left not armed"
    assert node.policy_startup_error == result.message
    node.jobs.call_async.assert_not_called()
    node.local_reason = lambda: ""
    result = asyncio.run(node.run(None, SimpleNamespace()))
    assert not result.success and "clear_errors" in result.message
    assert node.policy_startup_error == "axis_left not armed"
    node.jobs.call_async.assert_not_called()


def test_enable_restarts_even_an_existing_policy_and_waits_for_activation(adapters):
    module, _ = adapters

    async def exercise():
        node = pi_for_enable(module)
        job = asyncio.Future()
        node.jobs.call_async.return_value = job
        task = asyncio.create_task(node.run(None, SimpleNamespace()))
        await asyncio.sleep(0)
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
        assert node.policy_startup_error == result.message
        assert {
            "service": "outside policy range",
            "timeout": "timed out",
            "hardware": "encoder stream stale",
        }[failure] in result.message
        node.stop_policy.assert_called_once()

    asyncio.run(exercise())


def test_orin_uses_complete_readiness_and_only_explicit_clear_releases_latch(adapters):
    _, module = adapters
    node = object.__new__(module.OrinSupervisor)
    node.simulation_mode = False
    node.policy_startup_error = node.pi_startup_error = ""
    node.pi_hardware_at = module.time.monotonic()
    node.lease_timeout = 0.5
    node.pi_hardware_reason = "knee not armed"
    with pytest.raises(ValueError, match="knee not armed"):
        node.require_policy_start()
    node.pi_hardware_reason = ""
    assert "clear_errors" in node.policy_start_reason()
    node.jobs = SimpleNamespace(errors={"policy": "old"})
    result = node.job(
        SimpleNamespace(name="policy", operation="clear_errors"), SimpleNamespace()
    )
    assert result.success and not node.policy_startup_error
    assert not node.jobs.errors


def test_start_service_transport_failure_leaves_a_clearable_closed_gate(adapters):
    module, _ = adapters
    node = pi_for_enable(module)
    node.jobs.call_async.side_effect = OSError("Orin transport failed")
    result = asyncio.run(node.run(None, SimpleNamespace()))
    assert not result.success and "transport failed" in result.message
    assert node.gate.mode == module.Mode.HOLDING
    assert node.policy_enable is None
