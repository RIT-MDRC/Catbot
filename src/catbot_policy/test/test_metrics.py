"""Window accounting and missing measurements without ROS bindings."""

import importlib.util
import json
import math
import sys
from collections import deque
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock

import pytest


@pytest.fixture
def adapter(monkeypatch):
    modules = {
        "rclpy": {},
        "rclpy.node": {"Node": object},
        "rclpy.qos": dict.fromkeys(
            ("DurabilityPolicy", "QoSProfile", "ReliabilityPolicy"), Mock()
        ),
        "geometry_msgs.msg": {"Twist": object},
        "std_msgs.msg": {"String": object},
        "catbot_interfaces.msg": {
            "ActuatorPositionCommand": object,
            "PolicyAction": object,
            "PolicyActionAck": object,
            "PolicyReady": SimpleNamespace,
            "PolicyFeedback": object,
            "PolicyMetrics": SimpleNamespace,
        },
    }
    for name, attrs in modules.items():
        module = ModuleType(name)
        module.__dict__.update(attrs)
        monkeypatch.setitem(sys.modules, name, module)
    path = Path(__file__).parents[1] / "catbot_policy/node.py"
    spec = importlib.util.spec_from_file_location("metrics_adapter_test", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module.time, "monotonic", lambda: 15.0)
    monkeypatch.setattr(module.time, "process_time", lambda: 22.0)
    monkeypatch.setattr(
        module.resource, "getrusage", lambda _: SimpleNamespace(ru_maxrss=50000)
    )
    node = SimpleNamespace(
        startup_sequences=set(),
        startup_hold=False,
        metrics_started=10.0,
        adapter_cpu_started=20.0,
        worker=SimpleNamespace(ready={"device": "cpu"}),
        dt=0.02,
        samples=deque([(1.0, 3.0, 5.0, 7.0), (2.0, 4.0, 6.0, 8.0)]),
        published=2,
        missed=3,
        busy_ticks=4,
        discarded=5,
        worker_rss=260000,
        worker_cpu=12.0,
        worker_cpu_previous=7.0,
        metrics=Mock(),
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(to_msg=lambda: "publication stamp")
        ),
    )
    return module.PolicyNode.report_metrics, node


def test_typed_metrics_window_and_reset(adapter):
    report, node = adapter
    report(node)
    message = node.metrics.publish.call_args.args[0]
    assert message.stamp == "publication stamp"
    assert message.window_seconds == 5.0
    assert message.control_interval_ms == 20.0
    assert message.published_hz == 0.4
    assert message.sample_count == 2
    assert message.inference_p50_ms == 1.0
    assert message.round_trip_p95_ms == 3.0
    assert message.feedback_age_p99_ms == 5.0
    assert message.gate_p50_ms == 7.0
    assert message.adapter_cpu_percent_one_core == 40.0
    assert message.worker_cpu_percent_one_core == 100.0
    assert message.worker_peak_rss_kib == 260000.0
    assert (
        message.missed_timer_intervals,
        message.busy_ticks,
        message.discarded_results,
    ) == (3, 4, 5)
    assert not node.samples
    assert (node.published, node.missed, node.busy_ticks, node.discarded) == (
        0,
        0,
        0,
        0,
    )
    assert node.worker_cpu_previous == 12.0
    assert node.metrics_started == 15.0


def test_metrics_window_is_journaled(adapter):
    report, node = adapter
    node.journal = SimpleNamespace(dropped=0, error="", submit=Mock(return_value=True))
    report(node)
    kind, payload = node.journal.submit.call_args.args
    assert kind == "metrics"
    assert "stamp" not in payload
    assert payload["published_hz"] == 0.4
    assert payload["feedback_age_p99_ms"] == 5.0
    assert payload["gate_p95_ms"] == 7.0
    assert payload["discarded_results"] == 5
    json.dumps(payload, allow_nan=False)


def test_journaled_metrics_turn_unavailable_values_into_null(adapter):
    report, node = adapter
    node.samples.clear()
    node.journal = SimpleNamespace(dropped=0, error="", submit=Mock(return_value=True))
    report(node)
    _, payload = node.journal.submit.call_args.args
    assert payload["gate_p50_ms"] is None
    assert payload["inference_p95_ms"] is None
    json.dumps(payload, allow_nan=False)


def test_empty_window_and_unavailable_worker_stats(adapter):
    report, node = adapter
    node.samples.clear()
    node.published = 0
    node.worker_cpu_previous = None
    node.worker_rss = None
    report(node)
    message = node.metrics.publish.call_args.args[0]
    assert message.sample_count == 0
    assert message.published_hz == 0.0
    for prefix in ("inference", "round_trip", "feedback_age", "gate"):
        for percentile in ("p50", "p95", "p99"):
            assert math.isnan(getattr(message, f"{prefix}_{percentile}_ms"))
    assert math.isnan(message.worker_cpu_percent_one_core)
    assert math.isnan(message.worker_peak_rss_kib)


def test_first_worker_cpu_measurement_is_not_a_zero(adapter):
    report, node = adapter
    node.worker_cpu = None
    node.worker_cpu_previous = None
    report(node)
    assert math.isnan(
        node.metrics.publish.call_args.args[0].worker_cpu_percent_one_core
    )


@pytest.mark.parametrize("forwarded", [True, False])
def test_pi_acknowledgement_is_counted_without_gating_history(adapter, forwarded):
    report, node = adapter
    node.action_session = "session"
    node.worker.send = Mock()
    node.gate_pending = {7: ((1, 2, 3), 14.0)}
    ack = report.__globals__["PolicyNode"].action_ack
    before = (node.published, node.discarded, len(node.samples))
    ack(node, SimpleNamespace(session="old", sequence=7, forwarded=True))
    ack(node, SimpleNamespace(session="session", sequence=6, forwarded=True))
    assert node.gate_pending
    message = SimpleNamespace(session="session", sequence=7, forwarded=forwarded)
    ack(node, message)
    ack(node, message)
    # The worker is never acked from here: its history commit was already
    # released when the action was published locally.
    node.worker.send.assert_not_called()
    assert not node.gate_pending
    assert node.published == before[0] + int(forwarded)
    assert node.discarded == before[1] + int(not forwarded)
    assert len(node.samples) == before[2] + int(forwarded)
    if forwarded:
        # The gate sample is the publish-to-ack round trip: the module's
        # clock is frozen at 15.0 and the action was published at 14.0.
        assert node.samples[-1] == (1, 2, 3, 1000.0)


@pytest.mark.parametrize("verified", [True, False])
def test_readiness_requires_runtime_verification(adapter, verified):
    report, node = adapter
    node.action_session = "session"
    node.ready_publisher = Mock()
    node.worker.ready = {"bundle_id": "a" * 64, "verified": verified}
    report.__globals__["PolicyNode"]._publish_ready(node, True, "ready")
    message = node.ready_publisher.publish.call_args.args[0]
    assert message.session == "session" and message.bundle_id == "a" * 64
    assert message.ready is verified and message.verified is verified


def test_hardware_provider_contract_mismatch_blocks_readiness(adapter):
    report, node = adapter
    node.requires_contract = True
    node.contract_ready = True
    node.metadata = {"model_sha256": "expected", "policy_contract": {}, "settings": {}}
    node.mapping = {}
    node._publish_ready = Mock()
    with pytest.raises(ValueError, match="Provider model"):
        report.__globals__["PolicyNode"].contract_callback(
            node, SimpleNamespace(data='{"version":1,"model_sha256":"wrong"}')
        )
    assert not node.contract_ready
    node._publish_ready.assert_called_once_with(False, "provider contract mismatch")


def test_recording_health_is_published_without_changing_policy_accounting(adapter):
    import json

    report, node = adapter
    report.__globals__["String"] = SimpleNamespace
    status = {
        "dropped": 2,
        "error": "disk reserve",
        "queue_depth": 3,
        "high_watermark": 8,
        "capacity": 16,
    }
    node.journal = SimpleNamespace(
        dropped=2,
        error="disk reserve",
        status=lambda: status,
        submit=Mock(return_value=True),
    )
    node.recording_status = Mock()
    logger = Mock()
    node.get_logger = lambda: logger
    report(node)
    assert json.loads(node.recording_status.publish.call_args.args[0].data) == status
    logger.warning.assert_called_once()
    assert node.metrics.publish.call_args.args[0].discarded_results == 5


def test_inference_requests_obey_the_control_period(adapter):
    report, node = adapter
    tick = report.__globals__["PolicyNode"].tick
    node.last_tick = None
    node.last_step_started = 14.99
    node.pending = None
    node.contract_ready = True
    node.feedback = {"sample": "fresh"}
    node.received = 15.0
    node.feedback_timeout = 0.25
    node.worker.send = Mock()
    tick(node)
    node.worker.send.assert_not_called()
    node.last_step_started = 14.97
    node.sequence = node.epoch = 0
    node.command = [0, 0, 0]
    node.command_received = 15.0
    node.command_timeout = 0.5
    node.startup_activation_rate = None
    tick(node)
    node.worker.send.assert_called_once()
    assert node.pending["id"] == 1


def test_conditioned_provider_hardware_reaches_the_inference_feedback(adapter):
    report, node = adapter
    methods = report.__globals__["PolicyNode"]
    fixture = json.loads(
        (Path(__file__).parents[3] / "tests/fixtures/contract.json").read_text()
    )
    node.requires_contract = True
    node.metadata = fixture["metadata"]
    node.metadata["policy_contract"]["version"] = 6
    node.mapping = fixture["mapping"]
    provider = fixture["rollout"]["contract"]
    provider.update(
        mapping=node.mapping,
        policy_contract=node.metadata["policy_contract"],
        hardware=[i / 34 for i in range(34)],
    )
    node._publish_ready = Mock()
    methods.contract_callback(node, SimpleNamespace(data=json.dumps(provider)))
    node.pending = object()
    node.get_logger = Mock()
    node.journal = None
    methods.feedback_callback(node, SimpleNamespace(**fixture["feedback"]))
    assert node.feedback["hardware"] == provider["hardware"]
