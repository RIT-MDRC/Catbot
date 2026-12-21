"""Explicit retries recheck fresh source state; failures never substitute for it."""

import ast
import asyncio
import importlib.util
import json
import math
import sys
from concurrent.futures import Future as ConcurrentFuture
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock

import pytest
from catbot_supervisor.manual import ManualControl
from catbot_supervisor_pi.link_health import AcceptedHeartbeat
from catbot_supervisor_pi.rpi_configuration import OperationalSettings
from catbot_supervisor_pi.scripts import ScriptRunner

SUPERVISOR_PI_ROOT_DIR = Path(__file__).resolve().parents[1] / "catbot_supervisor_pi"


class _StartupModule(ModuleType):
    startup_pose_reason: Mock


class _ArtifactsModule(ModuleType):
    resolve_downloaded: Mock


class _PolicyPackage(ModuleType):
    startup: ModuleType
    artifacts: ModuleType


@pytest.fixture
def adapters(monkeypatch):
    """Pi node only.

    The Orin tests below are preserved here because catbot-orin has not
    picked them up yet; they skip rather than deleting the only copy of
    that coverage.
    """
    modules = {}
    for file in (SUPERVISOR_PI_ROOT_DIR / "node.py",):
        for statement in ast.walk(ast.parse(file.read_text())):
            if not isinstance(statement, ast.ImportFrom):
                continue
            name = statement.module or ""
            if not name.startswith((
                "rclpy",
                "rcl_interfaces",
                "catbot_interfaces",
                "std_msgs",
                "std_srvs",
            )):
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
    for name in ("node",):
        spec = importlib.util.spec_from_file_location(
            "activation_" + name, SUPERVISOR_PI_ROOT_DIR / (name + ".py")
        )
        assert spec is not None
        assert spec.loader is not None
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        result.append(module)
    return [*result, None]


def record_orin_state(
    node, *, preflight_passed=True, policy_ready=False, load_error=""
):
    node.link_health.record_accepted_heartbeat(
        node.link_health_now(),
        AcceptedHeartbeat(
            action_sequence=0,
            policy_active=False,
            policy_present=False,
            preflight_passed=preflight_passed,
            policy_ready=policy_ready,
            policy_verified=False,
            bundle_id="",
            load_error=load_error,
        ),
    )


def pi_for_enable(module):
    node = object.__new__(module.RpiSupervisor)
    node.policy_enable = None
    node.policy_startup_error = ""
    node.get_logger = Mock(return_value=Mock())
    node.manual = SimpleNamespace(active=lambda: False)
    node.runner = SimpleNamespace(active=False)
    node.gate = SimpleNamespace(
        mode=module.Mode.HOLDING,
        session="old",
        reason="holding",
        last_rejection="",
        orin_degraded_reason="",
        check=lambda now, require_action=True: True,
    )
    node.link_health = module.LinkHealthStatus(
        heartbeat_age_seconds=1.0,
        health_period_seconds=1.0,
        min_headroom_percent=10.0,
        max_temperature_c=80.0,
    )
    node.link_health_now = module.time.monotonic
    record_orin_state(node, preflight_passed=True)
    node.local_reason = lambda now=None: ""
    node.stop_policy = Mock()
    node.jobs = SimpleNamespace(service_is_ready=lambda: True, call_async=Mock())
    node.names = ("axis_left", "knee")
    node.script_link_required = False
    node.motor = SimpleNamespace(service_is_ready=lambda: True, call_async=Mock())
    node.settings = SimpleNamespace(
        policy_startup_timeout_seconds=120,
        policy_link_timeout_seconds=60,
        policy_job_timeout_seconds=30,
    )
    return node


def advance_past_link(module, node):
    """Link converged; the policy worker restart is dispatched."""
    node.update_policy_enable(module.time.monotonic())


def test_enable_rechecks_recovered_hardware_on_explicit_retry(adapters):
    module, _ = adapters

    async def exercise():
        node = pi_for_enable(module)
        node.local_reason = lambda now=None: "axis_left not armed"
        result = await node.run(None, SimpleNamespace())
        assert not result.success
        assert result.message == "axis_left not armed"
        node.jobs.call_async.assert_not_called()
        node.get_logger().error.assert_called_once_with(
            "Policy enable rejected: axis_left not armed"
        )
        node.local_reason = lambda now=None: ""
        job = asyncio.Future()
        node.jobs.call_async.return_value = job
        retry = asyncio.create_task(node.run(None, SimpleNamespace()))
        await asyncio.sleep(0)
        node.jobs.call_async.assert_not_called()
        advance_past_link(module, node)
        node.jobs.call_async.assert_called_once()
        assert not retry.done()
        node.finish_policy_enable(True, "running from current measured pose")
        assert (await retry).success

    asyncio.run(exercise())


def test_enable_rejected_during_boot_leaves_gate_in_boot(adapters):
    module, _ = adapters

    async def exercise():
        node = pi_for_enable(module)
        node.gate.mode = module.Mode.BOOT
        result = await node.run(None, SimpleNamespace())
        assert not result.success
        assert node.gate.mode is module.Mode.BOOT

    asyncio.run(exercise())


def test_enable_restarts_even_an_existing_policy_and_waits_for_activation(adapters):
    module, _ = adapters

    async def exercise():
        node = pi_for_enable(module)
        job = asyncio.Future()
        node.jobs.call_async.return_value = job
        task = asyncio.create_task(node.run(None, SimpleNamespace()))
        await asyncio.sleep(0)
        # Link stage first: nothing is dispatched until it converges.
        node.motor.call_async.assert_not_called()
        node.jobs.call_async.assert_not_called()
        advance_past_link(module, node)
        # Enable must not touch speed/acceleration: no motor command at
        # all, so operator tuning stays in effect for the policy run.
        node.motor.call_async.assert_not_called()
        request = node.jobs.call_async.call_args.args[0]
        assert request.name == "policy"
        assert request.operation == "restart"
        assert node.gate.mode == module.Mode.BOOT
        assert not task.done()
        job.set_result(SimpleNamespace(success=True))
        node.update_policy_enable(module.time.monotonic())
        assert node.policy_enable["accepted"]
        assert not task.done()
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
        advance_past_link(module, node)
        now = module.time.monotonic()
        if failure == "service":
            job.set_result(
                SimpleNamespace(success=False, message="knee outside policy range")
            )
        elif failure == "hardware":
            node.local_reason = lambda now=None: "encoder stream stale: knee"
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


@pytest.mark.skip(
    reason="OrinSupervisor lives in catbot-orin; port this test there before removing "
    "it here"
)
def test_orin_rechecks_source_readiness_and_keeps_failure_only_as_history(
    adapters, monkeypatch, tmp_path
):

    # catbot_policy lives in catbot-orin; stub its startup/artifacts
    # modules so this supervisor test stays runnable in the Catbot tree.
    startup = _StartupModule("catbot_policy.startup")
    artifacts = _ArtifactsModule("catbot_policy.artifacts")
    artifacts.resolve_downloaded = Mock()
    package = _PolicyPackage("catbot_policy")
    package.startup = startup
    package.artifacts = artifacts
    monkeypatch.setitem(sys.modules, "catbot_policy", package)
    monkeypatch.setitem(sys.modules, "catbot_policy.startup", startup)
    monkeypatch.setitem(sys.modules, "catbot_policy.artifacts", artifacts)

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
    assert not rejected.success
    assert rejected.message == "knee not armed"
    assert node.last_start_failure is not None
    assert node.last_start_failure["message"] == "knee not armed"
    assert node.last_start_failure is not None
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
    startup.startup_pose_reason = pose_check
    node.require_policy_start()
    pose_check.assert_called_once_with({}, {}, {})
    assert not node.pi_hardware_reason
    assert node.last_start_failure is not None
    assert node.last_start_failure["message"] == "knee not armed"
    assert not status.hardware_ready


@pytest.mark.skip(
    reason="OrinSupervisor lives in catbot-orin; port this test there before removing "
    "it here"
)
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
    assert node.pi_mode == "holding"
    assert node.pi_positions == {"knee": 12.0}
    for instant in (100.6, 99.0):
        now[0] = instant
        assert node.policy_start_reason() == "Pi hardware readiness stale"
        assert node.pi_mode == "unknown"
        assert node.pi_positions == {}


@pytest.mark.parametrize(
    "error", [OSError("Foundation transport failed"), KeyError("roster")]
)
def test_start_service_transport_failure_leaves_a_clearable_closed_gate(
    adapters, error
):
    module, _ = adapters

    async def exercise():
        node = pi_for_enable(module)
        node.jobs.call_async.side_effect = error
        task = asyncio.create_task(node.run(None, SimpleNamespace()))
        await asyncio.sleep(0)
        # Dispatch happens in update_policy_enable; even a non-listed
        # exception type resolves the enable instead of escaping tick.
        node.update_policy_enable(module.time.monotonic())
        result = await task
        assert not result.success
        assert type(error).__name__ in result.message
        assert node.policy_startup_error == result.message
        assert node.gate.mode == module.Mode.HOLDING
        assert node.policy_enable is None

    asyncio.run(exercise())


@pytest.mark.skip(
    reason="OrinSupervisor lives in catbot-orin; port this test there before removing "
    "it here"
)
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


def test_enable_does_not_require_motor_service_or_touch_limits(adapters):
    """No enable-time reset: a down Foundation motor service cannot block
    enable, and no trajectory command is sent, so non-default operator
    speed/acceleration configurations run as set."""
    module, _ = adapters

    async def exercise():
        node = pi_for_enable(module)
        node.motor.service_is_ready = lambda: False
        job = asyncio.Future()
        node.jobs.call_async.return_value = job
        task = asyncio.create_task(node.run(None, SimpleNamespace()))
        await asyncio.sleep(0)
        node.update_policy_enable(module.time.monotonic())
        assert node.policy_enable["stage"] == "job"
        node.motor.call_async.assert_not_called()
        node.jobs.call_async.assert_called_once()
        node.finish_policy_enable(True, "running from measured hardware pose")
        assert (await task).success

    asyncio.run(exercise())


def test_enable_link_stage_waits_for_convergence_then_proceeds(adapters):
    module, _ = adapters

    async def exercise():
        node = pi_for_enable(module)
        node.gate.check = lambda now, require_action=True: False
        node.gate.last_rejection = "waiting for first Orin heartbeat"
        record_orin_state(node, preflight_passed=False)
        job = asyncio.Future()
        node.jobs.call_async.return_value = job
        task = asyncio.create_task(node.run(None, SimpleNamespace()))
        await asyncio.sleep(0)
        node.update_policy_enable(module.time.monotonic())
        # Cold boot: enable waits bounded instead of failing, and
        # nothing is dispatched before the link converges.
        assert not task.done()
        assert node.policy_enable["stage"] == "link"
        assert node.policy_enable["detail"] == "waiting for first Orin heartbeat"
        node.motor.call_async.assert_not_called()
        node.jobs.call_async.assert_not_called()
        # Heartbeat arrives but preflight has not passed yet.
        node.gate.check = lambda now, require_action=True: True
        node.update_policy_enable(module.time.monotonic())
        assert node.policy_enable["stage"] == "link"
        assert "preflight" in node.policy_enable["detail"]
        node.motor.call_async.assert_not_called()
        # Converged: worker restart, with no trajectory reset.
        record_orin_state(node, preflight_passed=True)
        node.update_policy_enable(module.time.monotonic())
        assert node.policy_enable["stage"] == "job"
        node.motor.call_async.assert_not_called()
        node.jobs.call_async.assert_called_once()
        node.finish_policy_enable(True, "running from measured hardware pose")
        assert (await task).success

    asyncio.run(exercise())


def test_enable_link_stage_timeout_surfaces_waiting_reason(adapters):
    module, _ = adapters

    async def exercise():
        node = pi_for_enable(module)
        node.gate.check = lambda now, require_action=True: False
        node.gate.last_rejection = "waiting for first Orin heartbeat"
        task = asyncio.create_task(node.run(None, SimpleNamespace()))
        await asyncio.sleep(0)
        node.update_policy_enable(node.policy_enable["stage_deadline"])
        result = await task
        assert not result.success
        assert "link stage" in result.message
        assert "waiting for first Orin heartbeat" in result.message
        assert node.policy_startup_error == result.message
        assert node.gate.mode == module.Mode.HOLDING
        node.motor.call_async.assert_not_called()
        node.jobs.call_async.assert_not_called()

    asyncio.run(exercise())


def test_enable_waits_out_transient_local_freshness_reason(adapters):
    module, _ = adapters

    async def exercise():
        node = pi_for_enable(module)
        node.local_reason = lambda now=None: (
            "Foundation actuator heartbeat unavailable: knee (stale)"
        )
        job = asyncio.Future()
        node.jobs.call_async.return_value = job
        task = asyncio.create_task(node.run(None, SimpleNamespace()))
        await asyncio.sleep(0)
        node.update_policy_enable(module.time.monotonic())
        assert not task.done()
        assert node.policy_enable["stage"] == "link"
        node.local_reason = lambda now=None: ""
        node.update_policy_enable(module.time.monotonic())
        assert node.policy_enable["stage"] == "job"
        node.finish_policy_enable(True, "running from measured hardware pose")
        assert (await task).success

    asyncio.run(exercise())


@pytest.mark.parametrize("where", ["job_dispatch", "job_result"])
def test_enable_unexpected_exception_resolves_failed_not_hung(adapters, where):
    module, _ = adapters

    async def exercise():
        node = pi_for_enable(module)
        if where == "job_dispatch":
            node.jobs.call_async.side_effect = KeyError("roster")
        else:
            job = ConcurrentFuture()
            job.set_exception(KeyError("roster"))
            node.jobs.call_async.return_value = job
        task = asyncio.create_task(node.run(None, SimpleNamespace()))
        await asyncio.sleep(0)
        node.update_policy_enable(module.time.monotonic())
        result = await task
        assert not result.success
        assert "KeyError" in result.message
        assert node.policy_startup_error == result.message
        assert node.gate.mode == module.Mode.HOLDING
        assert node.policy_enable is None

    asyncio.run(exercise())


@pytest.mark.parametrize("stage", ["job", "hold"])
def test_enable_stage_timeout_names_the_stage(adapters, stage):
    module, _ = adapters

    async def exercise():
        node = pi_for_enable(module)
        node.jobs.call_async.return_value = ConcurrentFuture()
        task = asyncio.create_task(node.run(None, SimpleNamespace()))
        await asyncio.sleep(0)
        node.update_policy_enable(module.time.monotonic())
        if stage == "hold":
            job = node.policy_enable["job"]
            job.set_result(SimpleNamespace(success=True))
            node.update_policy_enable(module.time.monotonic())
            assert node.policy_enable["stage"] == "hold"
        assert node.policy_enable["stage"] == stage
        node.update_policy_enable(node.policy_enable["stage_deadline"])
        result = await task
        assert not result.success
        assert f"timed out in {stage} stage" in result.message
        assert node.policy_startup_error == result.message

    asyncio.run(exercise())


@pytest.fixture
def enable_ports(adapters, monkeypatch):
    """Drive public adapter callbacks with real decisions and fake ROS I/O."""
    module, _ = adapters
    clock = [100.0]
    monkeypatch.setattr(module, "time", SimpleNamespace(monotonic=lambda: clock[0]))

    class Service:
        def __init__(self, *, immediate):
            self.ready = True
            self.requests = []
            self.reply = ConcurrentFuture()
            if immediate:
                self.reply.set_result(SimpleNamespace(success=True, message="sent"))

        def service_is_ready(self):
            return self.ready

        def call_async(self, request):
            self.requests.append(request)
            return self.reply

    node = object.__new__(module.RpiSupervisor)
    node.names = ("left", "right")
    node.settings = OperationalSettings(
        policy_startup_timeout_seconds=10,
        policy_link_timeout_seconds=2,
        policy_job_timeout_seconds=2,
    )
    node.gate = module.ActionGate()
    node.gate.mode = module.Mode.HOLDING
    node.manual = ManualControl()
    node.script_name = ""
    node.script_position_at = float("inf")
    node.runner = ScriptRunner(node)
    node.policy_enable = None
    node.policy_startup_error = ""
    node.script_link_required = False
    node.state_cycle = None
    node.min_headroom = 10
    node.max_temperature = 80
    node.link_health = module.LinkHealthStatus(
        heartbeat_age_seconds=node.gate.limits.heartbeat_age,
        health_period_seconds=node.settings.health_period_seconds,
        min_headroom_percent=node.min_headroom,
        max_temperature_c=node.max_temperature,
    )
    node.link_health.record_health_sample({
        "sample_monotonic_seconds": clock[0],
        "errors": [],
        "interface_state": "up",
        "temperature_c": 40,
    })
    node.body_timeout = 0.5
    node.body, node.positions = {}, {}
    node.body_at = node.positions_at = float("-inf")
    node.motor = Service(immediate=True)
    node.jobs = Service(immediate=False)
    node.get_logger = Mock
    node.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=int(clock[0] * 1e9))
    )
    commands, acknowledgements = [], []
    node.output = SimpleNamespace(publish=commands.append)
    node.acks = SimpleNamespace(publish=acknowledgements.append)
    heartbeat_sequence = [0]

    def sample(*, session="old", ready=False):
        node.link_health.record_health_sample({
            "sample_monotonic_seconds": clock[0],
            "errors": [],
            "interface_state": "up",
            "temperature_c": 40,
        })
        node.body_state(
            SimpleNamespace(
                actuators=[
                    SimpleNamespace(
                        actuator_name=name,
                        ready=True,
                        heartbeat_available=True,
                        axis_state=8,
                        axis_error_flags=0,
                        motor_error_flags=0,
                        encoder_error_flags=0,
                        sensorless_error_flags=0,
                        controller_error_flags=0,
                    )
                    for name in node.names
                ]
            )
        )
        node.position_state(
            SimpleNamespace(
                actuators=[
                    SimpleNamespace(actuator_name=name, valid=True, position_degrees=0)
                    for name in node.names
                ]
            )
        )
        heartbeat_sequence[0] += 1
        probe = node.gate.probe(clock[0])
        node.heartbeat(
            SimpleNamespace(
                session=session,
                sequence=heartbeat_sequence[0],
                action_sequence=0,
                policy_active=ready,
                policy_present=ready,
                degraded=False,
                probe_id=probe,
                reason="",
                preflight_passed=True,
                policy_ready=ready,
                policy_verified=ready,
                bundle_id="fixture" if ready else "",
                load_error="",
            )
        )

    def advance(seconds):
        clock[0] += seconds
        sample()
        node.update_policy_enable(clock[0])

    sample()
    return SimpleNamespace(
        node=node,
        clock=clock,
        sample=sample,
        advance=advance,
        commands=commands,
        acknowledgements=acknowledgements,
    )


def test_run_rejects_job_reply_received_after_its_stage_deadline(enable_ports):
    async def exercise():
        ports = enable_ports
        run = asyncio.create_task(ports.node.run(None, SimpleNamespace()))
        await asyncio.sleep(0)
        ports.advance(0)
        ports.clock[0] += 2.01
        ports.node.jobs.reply.set_result(SimpleNamespace(success=True))
        ports.advance(0)
        await asyncio.sleep(0)
        assert run.done(), "A late job reply must resolve enable as a timeout"
        result = await run
        assert not result.success
        assert "timed out in job stage" in result.message
        assert not ports.commands

    asyncio.run(exercise())


def test_run_rejects_startup_hold_received_after_enable_deadline(enable_ports):
    async def exercise():
        ports = enable_ports
        run = asyncio.create_task(ports.node.run(None, SimpleNamespace()))
        await asyncio.sleep(0)
        ports.advance(0)
        ports.node.jobs.reply.set_result(SimpleNamespace(success=True))
        ports.advance(0)
        ports.clock[0] += 10.01
        ports.sample(session="new", ready=True)
        ports.node.action(
            SimpleNamespace(
                session="new",
                sequence=1,
                startup_hold=True,
                stamp=SimpleNamespace(sec=110, nanosec=10_000_000),
                command=SimpleNamespace(
                    actuator_names=["left", "right"], positions_degrees=[0, 0]
                ),
            )
        )
        ports.node.update_policy_enable(ports.clock[0])
        result = await run
        assert not result.success
        assert "timed out in hold stage" in result.message
        assert not ports.commands
        assert ports.acknowledgements[-1].forwarded is False

    asyncio.run(exercise())


@pytest.mark.parametrize("unavailable", ["motor", "jobs"])
def test_run_waits_for_service_discovery_before_configuring_actuators(
    enable_ports, unavailable
):
    async def exercise():
        ports = enable_ports
        service = getattr(ports.node, unavailable)
        service.ready = False
        run = asyncio.create_task(ports.node.run(None, SimpleNamespace()))
        await asyncio.sleep(0)
        ports.advance(0)
        assert not ports.node.motor.requests
        assert not run.done()
        service.ready = True
        ports.advance(0)
        ports.node.jobs.reply.set_result(SimpleNamespace(success=True))
        ports.advance(0)
        ports.sample(session="new", ready=True)
        ports.node.action(
            SimpleNamespace(
                session="new",
                sequence=1,
                startup_hold=True,
                stamp=SimpleNamespace(sec=100, nanosec=0),
                command=SimpleNamespace(
                    actuator_names=["left", "right"], positions_degrees=[0, 0]
                ),
            )
        )
        result = await run
        assert result.success
        assert ports.commands[-1].positions_degrees == [0, 0]
        assert ports.acknowledgements[-1].forwarded is True

    asyncio.run(exercise())


def test_status_ages_out_orin_and_health_then_recovers(adapters, monkeypatch):
    """Stale Orin/health state must not republish as current; fresh restores."""
    module, _ = adapters
    clock = [100.0]
    monkeypatch.setattr(module, "time", SimpleNamespace(monotonic=lambda: clock[0]))
    node = object.__new__(module.RpiSupervisor)
    node.names = ("left", "right")
    node.axis_ids = (0, 1)
    node.settings = OperationalSettings()
    node.gate = module.ActionGate()
    node.gate.mode = module.Mode.IDLE
    node.manual = SimpleNamespace(drag_timeout=0.5, tick=lambda now, feedback: [])
    node.get_parameter = lambda name: SimpleNamespace(value=0.5)
    node.get_logger = Mock
    node.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=SimpleNamespace)
    )

    def axis(axis_id):
        return SimpleNamespace(
            axis_id=axis_id,
            ready=True,
            heartbeat_available=True,
            heartbeat_monotonic_seconds=clock[0],
            axis_state=8,
            axis_error_flags=0,
            motor_error_flags=0,
            encoder_error_flags=0,
            sensorless_error_flags=0,
            controller_error_flags=0,
        )

    node.body = {"left": axis(0), "right": axis(1)}
    node.positions = {
        name: SimpleNamespace(
            valid=True, position_degrees=0.0, velocity_degrees_per_second=0.0
        )
        for name in node.names
    }
    node.body_at = node.positions_at = clock[0]
    node.body_timeout = 0.5
    node.min_headroom = 10.0
    node.max_temperature = 80.0

    def fresh_health():
        return {
            "sample_monotonic_seconds": clock[0],
            "cpu_count": 4,
            "interface": "eth0",
            "interface_state": "up",
            "temperature_c": 40.0,
            "system_cpu_headroom_percent": 50.0,
            "foundation_cpu_percent_one_core": 10.0,
            "policy_only_baseline_percent_one_core": 50.0,
            "baseline_source": "test",
            "foundation_pid": 123,
            "errors": [],
        }

    node.link_health = module.LinkHealthStatus(
        heartbeat_age_seconds=node.gate.limits.heartbeat_age,
        health_period_seconds=node.settings.health_period_seconds,
        min_headroom_percent=node.min_headroom,
        max_temperature_c=node.max_temperature,
    )
    node.link_health.record_health_sample(fresh_health())
    node.policy_enable = None
    node.policy_startup_error = ""
    node.recovery_deadline = None
    node.recovery_clear_at = None
    node.reboot_wait = None
    node.reboot_since = {}
    node.runner = SimpleNamespace(
        active=False, error="", prompt=None, index=0, tick=lambda now: None
    )
    node.script_name = ""
    node.script_link_required = False
    node.state_cycle = None
    node.hold_healthy = False
    node.remote_stop_at = float("-inf")
    node.emergency_attempt = float("-inf")
    node.heartbeat_recovery = SimpleNamespace(kind=None)
    node.scripts = {}
    published = []
    node.status = SimpleNamespace(publish=published.append)

    def heartbeat(sequence):
        node.heartbeat(
            SimpleNamespace(
                session="orin-session",
                sequence=sequence,
                action_sequence=sequence,
                policy_active=True,
                policy_present=True,
                degraded=False,
                probe_id=node.gate.probe(clock[0]),
                reason="",
                preflight_passed=True,
                policy_ready=True,
                policy_verified=True,
                bundle_id="b" * 64,
                load_error="",
            )
        )

    def tick():
        # Keep Foundation streams fresh so only Orin/health aging is tested.
        node.body_at = node.positions_at = clock[0]
        node.tick()
        return published[-1]

    heartbeat(1)
    status = tick()
    assert status.orin_policy_active is True
    assert status.orin_preflight_passed is True
    assert status.orin_policy_ready is True
    assert status.orin_policy_verified is True
    assert status.orin_bundle_id == "b" * 64
    assert status.health.available is True
    assert status.hardware_ready is True

    # Boundary: exactly heartbeat_age old is still fresh (gate uses <=).
    clock[0] += node.gate.limits.heartbeat_age
    assert tick().orin_policy_ready is True

    # Aged heartbeat: Orin fields clear; health (1 s old) is still current.
    clock[0] += 0.01
    status = tick()
    assert status.orin_action_sequence == 0
    assert status.orin_policy_active is False
    assert status.orin_preflight_passed is False
    assert status.orin_policy_ready is False
    assert status.orin_policy_verified is False
    assert not status.orin_bundle_id
    assert status.health.available is True

    # A replayed heartbeat must not resurrect the cleared fields.
    heartbeat(1)
    assert tick().orin_policy_active is False

    # Aged health sample: unavailable, timestamp retained, not hardware-ready.
    clock[0] += 2.0
    status = tick()
    assert status.health.available is False
    assert math.isclose(status.health.sample_monotonic_seconds, 100.0)
    assert status.hardware_ready is False
    assert node.system_reason(clock[0]) == "Pi health sample stale"

    # Recovery needs no operator action: next heartbeat + fresh sample.
    heartbeat(2)
    node.link_health.record_health_sample(fresh_health())
    status = tick()
    assert status.orin_policy_active is True
    assert status.orin_policy_ready is True
    assert status.health.available is True
    assert status.hardware_ready is True


def test_motor_step_dispatch_uses_decision_now_for_gate_and_health(
    adapters, monkeypatch
):
    """Gate and health checks in one dispatch decision share one timestamp.

    Health is exactly at its 3-period boundary at the decision time
    and stale at any later sample, so resampling inside dispatch would
    reject a decision that was valid at its decision time. The runner
    tick captures the decision time once and passes it in.
    """
    module, _ = adapters
    calls = []

    def monotonic():
        calls.append(103.01)
        return 103.01

    monkeypatch.setattr(module, "time", SimpleNamespace(monotonic=monotonic))
    node = object.__new__(module.RpiSupervisor)
    node.script_name = ""
    node.state_cycle = None
    node.script_link_required = True
    gate_calls = []
    node.gate = SimpleNamespace(
        reason="",
        check=lambda now, require_action=True: gate_calls.append(now) or True,
    )
    node.link_health = module.LinkHealthStatus(
        heartbeat_age_seconds=1.0,
        health_period_seconds=1.0,
        min_headroom_percent=10.0,
        max_temperature_c=80.0,
    )
    node.link_health.record_health_sample({
        "sample_monotonic_seconds": 100.0,
        "errors": [],
        "interface_state": "up",
        "temperature_c": 40.0,
        "system_cpu_headroom_percent": 50.0,
    })
    dispatched = object()
    node.motor = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=Mock(return_value=dispatched),
    )

    result = module.MotorStep("state", ("left",), 8).dispatch(node, 103.0)

    assert result is dispatched
    assert gate_calls == [103.0]
    assert calls == []
