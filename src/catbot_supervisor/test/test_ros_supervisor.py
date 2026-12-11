"""Real ROS adapters and a managed policy worker; Foundation hardware is doubled."""

import json
import time
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace

import pytest
import rclpy
from catbot_supervisor.core import Mode
from catbot_supervisor.node import RpiSupervisor
from catbot_supervisor.orin import OrinSupervisor
from catbot_supervisor.rpi_configuration import OperationalSettings
from catbot_supervisor.scripts import Step
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String, UInt64
from std_srvs.srv import Trigger

from catbot_interfaces.msg import (
    ActuatorErrorState,
    ActuatorKinematicState,
    ActuatorPositionCommand,
    BodyErrorState,
    BodyKinematicState,
    GroundTrackerStatus,
    OrinHeartbeat,
    PolicyAction,
    PolicyFeedback,
    SupervisorStatus,
)
from catbot_interfaces.srv import (
    GetSupervisorStatus,
    MotorCommand,
    RunScript,
    SupervisorJob,
)

FIXTURES = Path(__file__).resolve().parents[3] / "tests/fixtures"


@pytest.mark.ros
def test_managed_orin_policy_pi_gate_scripts_and_stale_emergency(tmp_path):
    from mapping_fixture import profile_values

    from catbot_description import load_profile, profile_hash

    fixture = json.loads((FIXTURES / "contract.json").read_text())
    profile = load_profile(profile_values(fixture["mapping"]))
    names = fixture["mapping"]["actuator_names"]
    # Fake worker validates the same bundle metadata and uses real pipes/acknowledgements.
    (tmp_path / "policy.json").write_text(json.dumps(fixture["metadata"]))
    (tmp_path / "run_worker.py").touch()
    (tmp_path / "uv.lock").touch()
    rclpy.init(
        args=[
            "--ros-args",
            "-p",
            "actuator_names:=" + json.dumps(names),
            "-p",
            "robot_description:=" + json.dumps(json.dumps(profile)),
            "-p",
            "homing_delay_seconds:=0.2",
            "-p",
            "ground_status_enabled:=true",
            "-p",
            f"policy_bundle:={tmp_path}",
            # Both nodes share a CI executor with worker startup and teardown.
            "-p",
            "clock_tolerance:=0.15",
            "-p",
            f"policy_worker_project:={tmp_path}",
            "-p",
            f"policy_uv_executable:={FIXTURES / 'fake_worker.py'}",
        ]
    )
    executor = MultiThreadedExecutor(num_threads=4)
    pi = orin = body = None
    try:
        pi, orin = RpiSupervisor(), OrinSupervisor()
        good = {
            "errors": [],
            "interface_state": "up",
            "temperature_c": 50.0,
            "system_cpu_headroom_percent": 80.0,
            "foundation_cpu_percent_one_core": 10.0,
        }
        pi.health.sample = lambda now: dict(good)
        pi.health_sample = dict(good)
        resources = {
            "cpu_percent": 10.0,
            "gpu_percent": None,
            "temperature_c": 50.0,
            "memory_used_bytes": 1000,
            "memory_total_bytes": 2000,
            "disk_free_bytes": 8 * 1024**3,
            "disk_total_bytes": 16 * 1024**3,
            "errors": [],
        }
        orin.resources.sample = lambda: dict(resources)
        orin.resource_sample = dict(resources)
        body = Node("supervisor_test_body", use_global_arguments=False)
        heartbeats = []
        body.create_subscription(
            OrinHeartbeat, "/orin/supervisor/heartbeat", heartbeats.append, 10
        )
        ground_pub = body.create_publisher(
            String,
            "/camera/ground/status",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        ground_reports = []
        body.create_subscription(
            GroundTrackerStatus,
            "/orin/supervisor/ground/status",
            ground_reports.append,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        states = dict.fromkeys(names, 1)
        positions = {
            name: offset if index % 3 == 2 else 0.0
            for index, (name, offset) in enumerate(
                zip(names, fixture["mapping"]["offsets_degrees"])
            )
        }
        faults = dict.fromkeys(names, 0)
        operations, received, completing = [], [], {}
        state_pub = body.create_publisher(
            BodyErrorState,
            "/body/state/error",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        feedback_pub = body.create_publisher(PolicyFeedback, "/policy/feedback", 1)
        position_pub = body.create_publisher(
            BodyKinematicState, "/body/state/position", 1
        )
        sensors_enabled = [True]
        contract_pub = body.create_publisher(
            String,
            "/policy/contract",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

        def motor(request, response):
            assert request.operation not in ("trajectory", "hold"), (
                "Arming must preserve controller configuration and target"
            )
            operations.append(
                (request.operation, request.state, list(request.actuator_names))
            )
            for name in request.actuator_names or names:
                if (
                    request.operation in ("idle", "emergency")
                    or request.operation == "fault_stop"
                    and (states[name] != 8 or faults[name])
                ):
                    states[name] = 1
                    completing.pop(name, None)
                elif request.operation == "state":
                    states[name] = request.state
                    if request.state in (4, 11):
                        completing[name] = time.monotonic() + 0.15
            response.success, response.message = True, "sent"
            return response

        body.create_service(MotorCommand, "/body/control/motor", motor)

        def position_command(message):
            received.append(message)
            positions.update(zip(message.actuator_names, message.positions_degrees))

        body.create_subscription(
            ActuatorPositionCommand, "/body/control/position", position_command, 1
        )
        body.create_subscription(
            ActuatorPositionCommand, "/body/control/move/position", position_command, 1
        )

        def publish():
            ground_pub.publish(
                String(
                    data=json.dumps(
                        {
                            "state": "error",
                            "confidence_percent": 12.0,
                            "correction_cm": -4.0,
                            "error": "Floor view obstructed",
                        }
                    )
                )
            )
            now = time.monotonic()
            for name, deadline in list(completing.items()):
                if now >= deadline:
                    states[name] = 1
                    del completing[name]
            state_pub.publish(
                BodyErrorState(
                    stamp=body.get_clock().now().to_msg(),
                    actuators=[
                        ActuatorErrorState(
                            actuator_name=name,
                            axis_id=index,
                            heartbeat_available=True,
                            ready=states[name] == 8,
                            axis_state=states[name],
                            encoder_error_flags=faults[name],
                        )
                        for index, name in enumerate(names)
                    ],
                )
            )
            position_pub.publish(
                BodyKinematicState(
                    actuators=[
                        ActuatorKinematicState(
                            actuator_name=name,
                            valid=True,
                            position_degrees=positions[name],
                        )
                        for name in names
                    ]
                )
            )
            contract_pub.publish(
                String(
                    data=json.dumps(
                        {
                            "version": 1,
                            **fixture["metadata"],
                            "mapping": fixture["mapping"],
                            "robot_profile_sha256": profile_hash(profile),
                        }
                    )
                )
            )
            if sensors_enabled[0]:
                import math

                values = dict(fixture["feedback"])
                values["joint_positions"] = [
                    math.radians((positions[name] - offset) * sign)
                    for name, sign, offset in zip(
                        names,
                        fixture["mapping"]["signs"],
                        fixture["mapping"]["offsets_degrees"],
                    )
                ]
                for key in ("previous_contact", "has_stance"):
                    values[key] = [bool(v) for v in values[key]]
                feedback_pub.publish(PolicyFeedback(**values))

        body.create_timer(0.02, publish)
        for node in (pi, orin, body):
            executor.add_node(node)

        def until(predicate, timeout=15):
            deadline = time.monotonic() + timeout
            while not predicate() and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.01)
            assert predicate(), pi.gate.reason + " " + pi.runner.error

        def call(service_type, topic, request, expected_success=True):
            client = body.create_client(service_type, topic)
            until(client.service_is_ready)
            future = client.call_async(request)
            until(future.done)
            result = future.result()
            assert result.success == expected_success, result.message
            body.destroy_client(client)
            return result

        until(lambda: pi.gate.mode == Mode.IDLE)
        until(lambda: not orin.preflight_reason() and not pi.gate.orin_degraded)
        assert not received and not orin.jobs.running("policy")
        assert not pi.runner.active and not pi.script_name
        call(RunScript, "/rpi/supervisor/script", RunScript.Request(name="startup"))
        until(lambda: pi.gate.mode == Mode.READY, timeout=30)
        assert not received, "Policy proposals must not cross the gate before RUNNING"
        assert orin.jobs.running("policy")
        assert [
            names_
            for operation, state, names_ in operations
            if operation == "state" and state == 4
        ] == [[name] for name in names]
        status = json.loads(
            call(
                GetSupervisorStatus,
                "/orin/supervisor/get_status",
                GetSupervisorStatus.Request(name="policy"),
            ).status_json
        )
        assert status["version"] == 1 and status["policy"]["ready"]
        assert status["ground"]["state"] == "error"
        assert status["ground"]["confidence_percent"] == 12.0
        assert status["ground"]["correction_cm"] == -4.0
        until(lambda: ground_reports and ground_reports[-1].state == "error")
        assert ground_reports[-1].confidence_percent == 12.0
        assert ground_reports[-1].correction_cm == -4.0
        assert ground_reports[-1].error == "Floor view obstructed"
        assert (
            status["policy"]["verified"]
            and status["policy"]["bundle_id"] == fixture["metadata"]["policy_sha256"]
        )
        assert pi.orin_preflight_passed and pi.orin_policy_verified
        # A subcomponent fault rejects homing without issuing any motor commands.
        faults["flk"] = 4
        until(lambda: pi.body["flk"].encoder_error_flags == 4)
        before = len(operations)
        result = pi.run_script(
            RunScript.Request(name="home_robot"), RunScript.Response()
        )
        assert not result.success and "encoder_error_flags" in result.message
        assert len(operations) == before
        until(lambda: pi.gate.mode == Mode.EMERGENCY and not pi.runner.active)
        faults["flk"] = 0
        until(lambda: pi.body["flk"].encoder_error_flags == 0)
        assert pi.gate.mode == Mode.EMERGENCY
        call(Trigger, "/rpi/supervisor/recover", Trigger.Request())
        until(lambda: pi.gate.mode == Mode.IDLE)
        call(RunScript, "/rpi/supervisor/script", RunScript.Request(name="home_robot"))
        until(lambda: pi.runner.prompt is not None, timeout=60)
        assert positions["flf"] == positions["frf"] == 30.0
        assert [
            ns for op, state, ns in operations if op == "state" and state == 11
        ] == [["flk", "frk", "blk", "brk", "flf", "frf", "blf", "brf"]]
        # No abduction operation may precede the operator's current confirmation.
        token = pi.runner.prompt["id"]
        call(RunScript, "/rpi/supervisor/respond", RunScript.Request(name=token))
        until(lambda: pi.gate.mode == Mode.HOLDING, timeout=60)
        assert [
            ns for op, state, ns in operations if op == "state" and state == 11
        ] == [
            ["flk", "frk", "blk", "brk", "flf", "frf", "blf", "brf"],
            ["fla"],
            ["fra"],
            ["bla"],
            ["bra"],
        ]
        received.clear()
        call(Trigger, "/rpi/supervisor/policy_stop", Trigger.Request())
        until(lambda: "policy" not in orin.jobs.children and not pi.gate.orin_degraded)
        assert pi.gate.mode == Mode.HOLDING and all(s == 8 for s in states.values())
        # Rejected starts do not automatically retry; the next operator start rechecks.
        previous_angle = positions["flf"]
        positions["flf"] = 100.0
        until(lambda: orin.pi_positions.get("flf") == 100.0)
        rejected = call(
            Trigger, "/rpi/supervisor/run", Trigger.Request(), expected_success=False
        )
        assert "outside policy range" in rejected.message and "flf" in rejected.message
        assert pi.gate.mode == Mode.HOLDING and not orin.jobs.running("policy")
        assert orin.last_start_failure["message"] == rejected.message
        heartbeats.clear()
        until(lambda: bool(heartbeats))
        assert not heartbeats[-1].policy_present and not heartbeats[-1].load_error
        positions["flf"] = previous_angle
        until(lambda: orin.pi_positions.get("flf") == previous_angle)
        assert pi.gate.mode == Mode.HOLDING and not orin.jobs.running("policy")
        # A stopped worker is started automatically by hardware-motion enable.
        previous_session = orin.session
        held = dict(positions)
        call(Trigger, "/rpi/supervisor/run", Trigger.Request())
        assert orin.session != previous_session
        until(lambda: received)
        assert dict(
            zip(received[0].actuator_names, received[0].positions_degrees)
        ) == pytest.approx(held)

        until(lambda: len(received) >= 5)
        assert pi.gate.mode == Mode.RUNNING
        assert orin.ground.status(time.monotonic())["state"] == "error"
        assert list(received[-1].actuator_names) == names
        # Re-enable while the worker is already running: restart its episode,
        # hold the NEW measured pose first, never join its in-progress action.
        call(Trigger, "/rpi/supervisor/idle", Trigger.Request())
        previous_session = orin.session
        positions["flf"] = 12.0
        until(lambda: abs(pi.positions["flf"].position_degrees - 12.0) < 1e-5)
        held = dict(positions)
        received.clear()
        call(Trigger, "/rpi/supervisor/run", Trigger.Request())
        assert orin.session != previous_session
        until(lambda: received)
        assert dict(
            zip(received[0].actuator_names, received[0].positions_degrees)
        ) == pytest.approx(held)
        faults["bra"] = 256
        until(lambda: pi.gate.mode == Mode.EMERGENCY and not pi.runner.active)
        count = len(received)
        assert pi.hold_healthy and states["bra"] == 1
        assert all(states[n] == 8 for n in names if n != "bra")
        until(lambda: not orin.jobs.running("policy"))
        assert len(received) == count, "Actuator fault forwarded an action"
        faults["bra"] = 0
        until(lambda: pi.body["bra"].encoder_error_flags == 0)
        assert pi.gate.mode == Mode.EMERGENCY
        call(Trigger, "/rpi/supervisor/recover", Trigger.Request())
        until(lambda: pi.gate.mode == Mode.IDLE)
        assert len(received) == count
        call(
            RunScript,
            "/rpi/supervisor/script",
            RunScript.Request(name="restart_policy"),
        )
        until(lambda: pi.gate.mode == Mode.READY, timeout=25)
        call(Trigger, "/rpi/supervisor/run", Trigger.Request())
        until(lambda: len(received) >= count + 5)
        sensors_enabled[0] = False
        until(lambda: pi.gate.mode == Mode.EMERGENCY)
        count = len(received)
        until(
            lambda: (
                not pi.runner.active and all(value == 1 for value in states.values())
            )
        )
        until(lambda: not orin.jobs.running("policy"))
        assert len(received) == count, "Emergency forwarded an action"
        sensors_enabled[0] = True
        call(Trigger, "/rpi/supervisor/recover", Trigger.Request())
        until(lambda: pi.gate.mode == Mode.IDLE)
        assert len(received) == count
        old_session = orin.session
        call(
            RunScript,
            "/rpi/supervisor/script",
            RunScript.Request(name="restart_policy"),
        )
        until(
            lambda: (
                orin.session != old_session
                and orin.policy_ready
                and pi.gate.mode == Mode.READY
            ),
            timeout=25,
        )
        assert orin.jobs.running("policy")
        assert len(received) == count
        call(RunScript, "/rpi/supervisor/script", RunScript.Request(name="shutdown"))
        until(lambda: not pi.runner.active)
        assert pi.gate.mode == Mode.SHUTDOWN
        # Rearm the hardware double explicitly for the independent lease check.
        states.update(dict.fromkeys(names, 8))
        until(lambda: not pi.local_reason() and not orin.pi_hardware_reason)
        # Independent clock replies do not renew the Pi action/probe lease.
        call(
            SupervisorJob,
            "/orin/supervisor/job",
            SupervisorJob.Request(name="policy", start=True),
        )
        until(lambda: orin.jobs.running("policy"))
        pi.probe_timer.cancel()
        until(lambda: not orin.jobs.running("policy"))
        assert not orin.jobs.pending
    finally:
        executor.shutdown()
        for node in (pi, orin, body):
            if node is not None:
                node.destroy_node()
        rclpy.shutdown()


@pytest.mark.ros
def test_local_homing_without_orin_or_policy():
    names = json.loads((FIXTURES / "contract.json").read_text())["mapping"][
        "actuator_names"
    ]
    rclpy.init(
        args=[
            "--ros-args",
            "-p",
            "actuator_names:=" + json.dumps(names),
            "-p",
            "homing_delay_seconds:=0.2",
        ]
    )
    executor = SingleThreadedExecutor()
    pi = body = None
    try:
        pi = RpiSupervisor()
        pi.health_sample = {
            "errors": [],
            "interface_state": "up",
            "temperature_c": 50.0,
            "system_cpu_headroom_percent": 80.0,
            "foundation_cpu_percent_one_core": 10.0,
        }
        pi.health.sample = lambda now: dict(pi.health_sample)
        body = Node("local_homing_test_body", use_global_arguments=False)
        states, positions, faults = (
            dict.fromkeys(names, 1),
            dict.fromkeys(names, 7.0),
            dict.fromkeys(names, 0),
        )
        axis_faults = dict.fromkeys(names, 0)
        operations, completing = [], {}
        calibrating = set()
        zero_moves = []
        state_pub = body.create_publisher(
            BodyErrorState,
            "/body/state/error",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        position_pub = body.create_publisher(
            BodyKinematicState, "/body/state/position", 1
        )

        def motor(request, response):
            # Calibration deliberately sends one speed-capped trajectory
            # batch first, to overwrite the drives' saved config before any
            # motion: it must precede every state operation (idle/emergency
            # housekeeping from earlier phases may already be logged), and
            # one default-restoring batch last, after calibration ran.
            # Arming itself must still never reconfigure.
            assert (
                request.operation != "hold"
                and (
                    request.operation != "trajectory_cap"
                    or not any(op == "state" for op, _, _ in operations)
                )
                and (
                    request.operation != "trajectory_default"
                    or any(op == "state" for op, _, _ in operations)
                )
            ), "Arming must preserve controller configuration and target"
            if request.operation == "trajectory_cap":
                assert request.value > 0
                assert request.accel_value > 0
            else:
                assert request.value == 0
                assert request.accel_value == 0
            operations.append(
                (request.operation, request.state, list(request.actuator_names))
            )
            if request.operation == "state" and request.state == 8:
                assert not calibrating, "Arming before every axis finished calibration"
                assert all(state != 11 for state in states.values()), (
                    "Arming before the complete homing group finished"
                )
            if (
                request.operation == "state"
                and request.state == 11
                and any(op == "state" and state == 3 for op, state, _ in operations)
                and not any(
                    op == "state" and state == 11 for op, state, _ in operations[:-1]
                )
            ):
                assert all(
                    states[name] == 8 for name in ("fla", "fra", "bla", "bra")
                ), "Abduction axes must be armed after calibration and before homing"
            for index, name in enumerate(request.actuator_names or names):
                if request.operation in ("idle", "emergency"):
                    states[name] = 1
                    completing.pop(name, None)
                elif request.operation == "clear_errors":
                    axis_faults[name] = 0
                elif request.operation == "state":
                    states[name] = 4 if request.state == 3 else request.state
                    if request.state == 3:
                        calibrating.add(name)
                    if request.state in (3, 4, 11):
                        completing[name] = time.monotonic() + 0.1 + index * 0.04
                elif request.operation == "fault_stop" and (
                    states[name] != 8 or faults[name] or axis_faults[name]
                ):
                    states[name] = 1
                    completing.pop(name, None)
            response.success = True
            return response

        body.create_service(MotorCommand, "/body/control/motor", motor)

        def explicit_move(msg):
            targets = dict(zip(msg.actuator_names, msg.positions_degrees))
            if targets == dict.fromkeys(names, 0.0):
                assert all(state == 8 for state in states.values())
                assert [
                    ns for op, state, ns in operations if op == "state" and state == 11
                ][-1] == ["fla", "fra"]
                zero_moves.append(dict(targets))
                # One joint has not reached its target: holding must wait for it.
                targets.pop(names[-1])
            positions.update(targets)
            for name in msg.actuator_names:
                states[name] = 8

        body.create_subscription(
            ActuatorPositionCommand,
            "/body/control/move/position",
            explicit_move,
            1,
        )

        def publish():
            for name, deadline in list(completing.items()):
                if time.monotonic() >= deadline:
                    if name in calibrating and states[name] == 4:
                        states[name] = 7
                        completing[name] = time.monotonic() + 0.08
                        continue
                    states[name] = 1
                    calibrating.discard(name)
                    del completing[name]
            state_pub.publish(
                BodyErrorState(
                    actuators=[
                        ActuatorErrorState(
                            actuator_name=name,
                            heartbeat_available=True,
                            ready=states[name] == 8,
                            axis_state=states[name],
                            controller_error_flags=faults[name],
                            axis_error_flags=axis_faults[name],
                        )
                        for name in names
                    ]
                )
            )
            position_pub.publish(
                BodyKinematicState(
                    actuators=[
                        ActuatorKinematicState(
                            actuator_name=name,
                            valid=True,
                            position_degrees=positions[name],
                        )
                        for name in names
                    ]
                )
            )

        body.create_timer(0.02, publish)
        executor.add_node(pi)
        executor.add_node(body)

        def until(predicate, timeout=10):
            deadline = time.monotonic() + timeout
            while not predicate() and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.01)
            assert predicate(), pi.gate.reason

        def script():
            result = pi.run_script(
                RunScript.Request(name="home_robot"), RunScript.Response()
            )
            assert result.success, result.message

        until(lambda: pi.gate.mode == Mode.IDLE and pi.body_fresh())
        # An explicit script move can start from idle without separate arm steps.
        reason = pi.local_reason()
        assert reason.startswith("Foundation actuator not ready: ")
        assert "brk (IDLE/disarmed (state 1), no controller faults" in reason
        pi.scripts["move_check"] = lambda names: [
            Step("position", names=("flf",), positions=(12.0,)),
            Step("wait_position", names=("flf",), positions=(12.0,)),
            Step("wait_operator", "Move complete; keep the remaining axes idle"),
        ]
        assert pi.run_script(
            RunScript.Request(name="move_check"), RunScript.Response()
        ).success
        until(lambda: pi.runner.prompt is not None)
        assert positions["flf"] == 12.0 and states["flf"] == 8
        assert all(states[name] == 1 for name in names if name != "flf")
        assert not any(op == "state" and state == 8 for op, state, ns in operations)
        pi.emergency(Trigger.Request(), Trigger.Response())
        until(lambda: not pi.runner.active and all(s == 1 for s in states.values()))
        # A new emergency supersedes a pending Foundation recovery response.
        assert pi.recover(Trigger.Request(), Trigger.Response()).success
        pi.emergency(Trigger.Request(), Trigger.Response())
        until(lambda: not pi.runner.active)
        assert pi.gate.mode == Mode.EMERGENCY
        assert pi.recover(Trigger.Request(), Trigger.Response()).success
        until(lambda: pi.gate.mode == Mode.IDLE)
        statuses = []
        body.create_subscription(
            SupervisorStatus,
            "/rpi/supervisor/status",
            lambda msg: statuses.append(
                {
                    "available_scripts": list(msg.available_scripts),
                    "operator_prompt": {
                        "id": msg.operator_prompt.id,
                        "text": msg.operator_prompt.text,
                    },
                }
            ),
            1,
        )
        pi.scripts["future_check"] = lambda names: [
            Step("wait_operator", "Future script prompt")
        ]
        until(lambda: statuses and "future_check" in statuses[-1]["available_scripts"])
        assert not pi.runner.active
        result = pi.run_script(
            RunScript.Request(name="future_check"), RunScript.Response()
        )
        assert result.success
        until(lambda: pi.runner.prompt is not None)
        assert pi.runner.prompt["text"] == "Future script prompt"
        pi.emergency(Trigger.Request(), Trigger.Response())
        until(lambda: not pi.runner.active)
        assert pi.recover(Trigger.Request(), Trigger.Response()).success
        until(lambda: pi.gate.mode == Mode.IDLE)
        # Calibration is independently requested and does not need a policy peer.
        result = pi.run_script(
            RunScript.Request(name="calibrate"), RunScript.Response()
        )
        assert result.success
        until(lambda: bool(zero_moves), timeout=60)
        assert [ns for op, state, ns in operations if op == "state" and state == 3] == [
            names
        ]
        assert [
            ns for op, state, ns in operations if op == "state" and state == 11
        ] == [
            ["flk", "frk", "blk", "brk", "flf", "frf", "blf", "brf"],
            ["bla", "bra"],
            ["fla", "fra"],
        ]
        assert all(state == 8 for state in states.values())
        assert positions[names[-1]] == 7.0
        assert all(positions[name] == 0.0 for name in names[:-1])
        assert zero_moves == [dict.fromkeys(names, 0.0)]
        for _ in range(20):
            executor.spin_once(timeout_sec=0.01)
        assert pi.runner.active and pi.gate.mode != Mode.HOLDING
        positions[names[-1]] = 0.0
        until(lambda: pi.gate.mode == Mode.HOLDING)
        assert [ns for op, state, ns in operations if op == "state" and state == 11][
            -1
        ] == ["fla", "fra"]
        assert all(state == 8 for state in states.values())
        assert all(position == 0.0 for position in positions.values())
        assert not pi.jobs.service_is_ready()
        # A single actuator fault holds every other healthy axis, with no peer.
        faults["bra"] = 256
        until(lambda: pi.gate.mode == Mode.EMERGENCY and not pi.runner.active)
        assert pi.hold_healthy
        assert states["bra"] == 1
        assert all(states[n] == 8 for n in names if n != "bra")
        assert "bra" in pi.gate.reason
        assert "controller_error_flags=256 [UNDECODED]" in pi.gate.reason
        assert "motor_error_flags=0 [NONE]" in pi.gate.reason
        assert pi.recover(Trigger.Request(), Trigger.Response()).success
        until(
            lambda: (
                pi.gate.reason == "Foundation recovery timed out"
                and not pi.runner.active
            )
        )
        assert pi.hold_healthy
        assert states["bra"] == 1
        assert all(states[n] == 8 for n in names if n != "bra")
        faults["bra"] = 0
        until(lambda: pi.body["bra"].controller_error_flags == 0)
        assert pi.recover(Trigger.Request(), Trigger.Response()).success
        until(lambda: pi.gate.mode == Mode.IDLE)
        assert all(states[n] == 8 for n in names if n != "bra")
        # Explicit e-stop still disarms every motor.
        pi.emergency(Trigger.Request(), Trigger.Response())
        until(lambda: not pi.runner.active and all(s == 1 for s in states.values()))
        assert not pi.hold_healthy
        axis_faults["bra"] = 8192
        until(lambda: pi.body["bra"].axis_error_flags == 8192)
        recovery_start = len(operations)
        assert pi.recover(Trigger.Request(), Trigger.Response()).success
        until(lambda: pi.gate.mode == Mode.IDLE)
        assert operations[recovery_start:] == [
            ("clear_errors", 0, names),
            ("recover", 0, []),
        ]
        assert all(state == 1 for state in states.values())
        # A fault also aborts a local sequence, retaining healthy knees/flexion.
        script()
        until(
            lambda: (
                pi.runner.active and pi.runner.steps[pi.runner.index].kind == "delay"
            )
        )
        faults["flk"] = 4
        until(lambda: pi.gate.mode == Mode.EMERGENCY)
        until(lambda: not pi.runner.active)
        assert states["flk"] == 1
        assert all(
            states[n] == 8 for n in ("frk", "blk", "brk", "flf", "frf", "blf", "brf")
        )
        faults["flk"] = 0
        until(lambda: pi.body["flk"].controller_error_flags == 0)
        assert pi.recover(Trigger.Request(), Trigger.Response()).success
        until(lambda: pi.gate.mode == Mode.IDLE)
        operations.clear()
        script()
        until(lambda: pi.runner.prompt is not None, timeout=60)
        assert positions["flf"] == positions["frf"] == 30.0
        assert not any(
            op == "state" and state == 11 and ns == ["fla"]
            for op, state, ns in operations
        )
        assert pi.respond(
            RunScript.Request(name=pi.runner.prompt["id"]), RunScript.Response()
        ).success
        until(lambda: pi.gate.mode == Mode.HOLDING, timeout=60)
        assert all(s == 8 for s in states.values())
        assert pi.gate.heartbeat_at is None
        assert not pi.jobs.service_is_ready()
        # No Orin: enable waits bounded in the link stage (cold-boot
        # convergence) instead of failing immediately, with the
        # waiting reason surfaced; operator stop cancels it.
        enable = executor.create_task(pi.run(Trigger.Request(), Trigger.Response()))
        until(lambda: pi.policy_enable is not None)
        until(lambda: "waiting for first Orin heartbeat" in pi.policy_enable["detail"])
        assert pi.policy_enable["stage"] == "link"
        # Stop cancels the pending enable even though the Orin job
        # service is unavailable to confirm the remote stop.
        pi.policy_stop(Trigger.Request(), Trigger.Response())
        until(lambda: enable.done())
        assert not enable.result().success
        assert pi.policy_enable is None
        # A later local fault retains holds; explicit e-stop overrides it.
        faults["fra"] = 8
        until(lambda: pi.gate.mode == Mode.EMERGENCY)
        until(lambda: not pi.runner.active)
        assert pi.hold_healthy and states["fra"] == 1
        assert all(states[n] == 8 for n in names if n != "fra")
        pi.emergency(Trigger.Request(), Trigger.Response())
        until(lambda: not pi.runner.active and all(s == 1 for s in states.values()))
        assert not pi.hold_healthy
    finally:
        executor.shutdown()
        for node in (pi, body):
            if node is not None:
                node.destroy_node()
        rclpy.shutdown()


@pytest.mark.ros
@pytest.mark.parametrize("signal_name", ["SIGINT", "SIGTERM"])
def test_pi_process_keeps_ros_live_for_signal_cleanup(tmp_path, signal_name):
    import signal
    import subprocess
    import sys

    ready = tmp_path / "ready"
    events = tmp_path / "events"
    code = r"""
import sys
from pathlib import Path
from types import SimpleNamespace
import rclpy
from rclpy.node import Node
import catbot_supervisor.node as target
ready, events = map(Path, sys.argv[1:])
def record(value):
    with events.open('a') as stream:
        stream.write(value + '\n')
class Fake(Node):
    def __init__(self):
        super().__init__('shutdown_test_pi')
        self.settings = target.OperationalSettings()
        self.runner = SimpleNamespace(active=True)
        self.create_timer(.02, self.tick)
    def tick(self):
        ready.touch()
        if events.exists():
            self.runner.active = False
    def enter_emergency(self, reason):
        assert rclpy.ok(), 'ROS shut down before emergency cleanup'
        record('emergency')
    def destroy_node(self):
        assert rclpy.ok(), 'ROS shut down before node destruction'
        record('destroy')
        return super().destroy_node()
target.RpiSupervisor = Fake
target.main()
assert not rclpy.ok()
record('context_shutdown')
"""
    child = subprocess.Popen(
        [sys.executable, "-c", code, str(ready), str(events)],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    try:
        deadline = time.monotonic() + 15
        while (
            not ready.exists() and child.poll() is None and time.monotonic() < deadline
        ):
            time.sleep(0.02)
        assert ready.exists(), "Child did not start spinning"
        child.send_signal(getattr(signal, signal_name))
        stdout, stderr = child.communicate(timeout=10)
        assert child.returncode == 0, stdout + stderr
        assert events.read_text().splitlines() == [
            "emergency",
            "destroy",
            "context_shutdown",
        ]
        assert "Traceback" not in stderr
    finally:
        if child.poll() is None:
            child.kill()
            child.communicate()


@pytest.mark.ros
def test_zero_dispatch_publishes_only_to_non_arming_position_path(monkeypatch):
    from types import SimpleNamespace
    from unittest.mock import Mock

    import catbot_supervisor.node as supervisor_node

    monkeypatch.setattr(supervisor_node, "health_reason", lambda *_: "")
    axis = SimpleNamespace(
        heartbeat_available=True, axis_error_flags=0, axis_state=8, ready=True
    )
    output = Mock()
    output.get_subscription_count.return_value = 1
    moves = Mock()
    moves.get_subscription_count.return_value = 1
    pi = SimpleNamespace(
        settings=OperationalSettings(),
        axis_ids=tuple(range(12)),
        controller_boards={axis: axis & ~1 for axis in range(12)},
        script_name="zero_flk",
        state_cycle=None,
        script_link_required=False,
        health_sample={},
        min_headroom=0,
        max_temperature=80,
        body_fresh=lambda: True,
        body={"flk": axis},
        output=output,
        moves=moves,
    )
    step = Step("position_armed", names=("flk",), positions=(0.0,))
    result = RpiSupervisor.dispatch(pi, step)
    assert result.result().success
    msg = output.publish.call_args.args[0]
    assert list(msg.actuator_names) == ["flk"]
    assert list(msg.positions_degrees) == [0.0]
    moves.publish.assert_not_called()
    axis.axis_state = 1
    with pytest.raises(RuntimeError, match="closed loop"):
        RpiSupervisor.dispatch(pi, step)
    assert output.publish.call_count == 1


@pytest.mark.ros
def test_cpu_health_warning_is_advisory_and_rate_limited(monkeypatch):
    from types import SimpleNamespace
    from unittest.mock import Mock

    import catbot_supervisor.node as supervisor_node

    clock = [100.0]
    monkeypatch.setattr(supervisor_node.time, "monotonic", lambda: clock[0])
    sample = {
        "errors": [],
        "interface_state": "up",
        "temperature_c": 50.0,
        "system_cpu_headroom_percent": 3.0,
        "foundation_cpu_percent_one_core": 95.0,
    }
    logger = Mock()
    node = SimpleNamespace(
        settings=OperationalSettings(),
        axis_ids=tuple(range(12)),
        controller_boards={axis: axis & ~1 for axis in range(12)},
        health=SimpleNamespace(sample=lambda _: dict(sample)),
        min_headroom=10.0,
        get_logger=lambda: logger,
    )
    RpiSupervisor.sample_health(node)
    assert "headroom low" in logger.warning.call_args.args[0]
    assert supervisor_node.health_reason(node.health_sample) == ""
    clock[0] = 101.0
    RpiSupervisor.sample_health(node)
    assert logger.warning.call_count == 1
    clock[0] = 131.0
    RpiSupervisor.sample_health(node)
    assert logger.warning.call_count == 2


@pytest.mark.ros
def test_reboot_reports_partial_reconnection_and_late_heartbeat():
    from catbot_interfaces.srv import RebootControllers

    names = ["axis" + str(i) for i in range(12)]
    rclpy.init(
        args=[
            "--ros-args",
            "-p",
            "actuator_names:=" + json.dumps(names),
            "-p",
            "controller_reconnect_timeout:=0.5",
        ]
    )
    executor = SingleThreadedExecutor()
    pi, body = RpiSupervisor(), Node("reboot_test_body")
    try:
        executor.add_node(pi)
        executor.add_node(body)
        body.create_service(
            MotorCommand, "/body/control/motor", lambda _, response: response
        )
        requests = []

        def reboot(request, response):
            requests.append(list(request.actuator_names))
            response.sent_boards = [0, 2]
            response.success = True
            return response

        body.create_service(
            RebootControllers, "/body/control/reboot_controllers", reboot
        )
        client = body.create_client(
            RebootControllers, "/rpi/supervisor/reboot_controllers"
        )
        assert client.wait_for_service(timeout_sec=3)
        assert pi.reboot_client.wait_for_service(timeout_sec=3)
        initial = time.monotonic()

        def feedback(late=False):
            pi.body_state(
                BodyErrorState(
                    actuators=[
                        ActuatorErrorState(
                            actuator_name=name,
                            axis_id=i,
                            axis_state=1,
                            heartbeat_available=True,
                            heartbeat_monotonic_seconds=(
                                initial if i == 3 and not late else time.monotonic()
                            ),
                        )
                        for i, name in enumerate(names)
                    ]
                )
            )

        feedback()
        pi.enter_emergency("operator emergency")
        future = client.call_async(
            RebootControllers.Request(actuator_names=[names[1], names[2]])
        )
        deadline = time.monotonic() + 4
        while not future.done() and time.monotonic() < deadline:
            feedback()
            executor.spin_once(timeout_sec=0.01)
        assert future.done()
        result = future.result()
        assert requests == [[names[1], names[2]]]
        assert not result.success and list(result.sent_boards) == [0, 2]
        assert list(result.reconnected_boards) == [0]
        assert pi.missing_controller_axes() == [3]
        feedback(late=True)
        assert pi.missing_controller_axes() == []
        assert pi.gate.mode == Mode.EMERGENCY
    finally:
        executor.shutdown()
        pi.destroy_node()
        body.destroy_node()
        rclpy.shutdown()


@pytest.mark.ros
def test_manual_supervisor_rejects_policy_faults_and_reordered_commands(monkeypatch):
    from types import SimpleNamespace
    from unittest.mock import Mock

    from catbot_supervisor.manual import ManualControl

    from catbot_interfaces.srv import ManualPosition

    monkeypatch.setattr("catbot_supervisor.node.time.monotonic", lambda: 10.0)
    axis = SimpleNamespace(
        heartbeat_available=True,
        axis_state=1,
        axis_error_flags=0,
        motor_error_flags=0,
        encoder_error_flags=0,
        sensorless_error_flags=0,
        controller_error_flags=0,
    )
    moves = Mock()
    moves.get_subscription_count.return_value = 1
    logger = Mock()
    node = SimpleNamespace(
        get_logger=lambda: logger,
        settings=OperationalSettings(),
        axis_ids=tuple(range(12)),
        controller_boards={axis: axis & ~1 for axis in range(12)},
        gate=SimpleNamespace(mode=Mode.IDLE),
        runner=SimpleNamespace(active=False),
        system_reason=lambda: "",
        names=("flk",),
        body={"flk": axis},
        positions={"flk": SimpleNamespace(valid=True)},
        positions_at=10.0,
        body_timeout=0.5,
        manual_limits={"flk": (-55.0, 55.0)},
        manual_limits_at=10.0,
        manual=ManualControl(),
        manual_seen={},
        moves=moves,
    )

    def call(sequence, position=20.0):
        request = ManualPosition.Request(
            client_id="test",
            sequence=sequence,
            actuator_name="flk",
            position_degrees=position,
            streaming=False,
        )
        return RpiSupervisor.manual_position(node, request, ManualPosition.Response())

    node.gate.mode = Mode.RUNNING
    assert not call(1).success
    node.gate.mode = Mode.IDLE
    assert not call(2, 56.0).success
    assert call(3).success
    moves.publish.assert_called_once()
    assert not call(2).success
    axis.motor_error_flags = 1
    assert not call(4).success
    moves.publish.assert_called_once()
    import asyncio

    node.policy_enable = None
    result = asyncio.run(RpiSupervisor.run(node, None, Trigger.Response()))
    assert not result.success
    logger.error.assert_called_once_with("Policy enable rejected: " + result.message)
    valid = SimpleNamespace(name="manual_drag_timeout", value=0.8)
    invalid = SimpleNamespace(name="manual_drag_timeout", value=-1.0)
    assert RpiSupervisor.validate_manual_parameters(node, [valid]).successful
    assert not RpiSupervisor.validate_manual_parameters(node, [invalid]).successful


@pytest.mark.ros
@pytest.mark.parametrize(
    "outcome", ["clear", "persistent", "send_failure", "superseded"]
)
@pytest.mark.parametrize("fault", [0, 8192, 768])
@pytest.mark.parametrize("hold_healthy", [False, True])
def test_recover_clears_all_errors_and_preserves_original_stop_checks(
    outcome, fault, hold_healthy
):
    from concurrent.futures import Future
    from types import MethodType, SimpleNamespace
    from unittest.mock import Mock

    from catbot_supervisor.homing import ERROR_FIELDS

    axis = SimpleNamespace(
        **dict.fromkeys(ERROR_FIELDS, 0), axis_state=1, heartbeat_available=True
    )
    axis.axis_error_flags = fault
    if fault == 768:
        axis.encoder_error_flags = 128
        axis.controller_error_flags = 32
    calls, futures = [], []

    def send(request):
        calls.append(request)
        future = Future()
        futures.append(future)
        return future

    pi = SimpleNamespace(
        settings=OperationalSettings(),
        axis_ids=tuple(range(12)),
        controller_boards={axis: axis & ~1 for axis in range(12)},
        body={"a": axis},
        names=("a",),
        body_at=0.0,
        body_fresh=lambda: True,
        emergency_stopped=lambda: True,
        gate=SimpleNamespace(mode=Mode.EMERGENCY, recover=Mock()),
        runner=SimpleNamespace(active=False),
        reboot_wait=None,
        recovery_deadline=None,
        recovery_generation=0,
        recovery_clear_at=None,
        hold_healthy=hold_healthy,
        recovery_automatic=False,
        enter_emergency=Mock(),
        motor=SimpleNamespace(service_is_ready=lambda: True, call_async=send),
    )
    pi._recover_foundation = MethodType(RpiSupervisor._recover_foundation, pi)
    pi._advance_recovery = MethodType(RpiSupervisor._advance_recovery, pi)
    assert RpiSupervisor.recover(pi, Trigger.Request(), Trigger.Response()).success
    assert [(r.operation, list(r.actuator_names)) for r in calls] == [
        ("clear_errors", ["a"])
    ]
    assert not RpiSupervisor.recover(pi, Trigger.Request(), Trigger.Response()).success
    if outcome == "superseded":
        pi.recovery_generation += 1
    futures[0].set_result(
        SimpleNamespace(success=outcome != "send_failure", message="send failed")
    )
    if outcome == "send_failure":
        pi.enter_emergency.assert_called_once()
    elif outcome == "superseded":
        assert pi.recovery_clear_at is None
    else:
        if outcome == "clear":
            for field in ERROR_FIELDS:
                setattr(axis, field, 0)
        else:
            axis.axis_error_flags = 8192
        pi.body_at = pi.recovery_clear_at - 0.1
        pi._advance_recovery()
        assert len(calls) == 1  # An older report cannot complete recovery.
        pi.body_at = pi.recovery_clear_at + 0.1
        pi._advance_recovery()
        if outcome == "persistent" and hold_healthy:
            assert len(calls) == 1
        else:
            assert calls[-1].operation == "recover"
            futures[-1].set_result(SimpleNamespace(success=True))
            pi.gate.recover.assert_called_once()
            assert pi.recovery_deadline is None
    assert all(r.operation in ("clear_errors", "recover") for r in calls)
    if (
        outcome in ("send_failure", "superseded")
        or outcome == "persistent"
        and hold_healthy
    ):
        pi.gate.recover.assert_not_called()


@pytest.mark.ros
@pytest.mark.parametrize(
    "reason", ["Foundation actuator heartbeat unavailable: frk", "Orin heartbeat lost"]
)
@pytest.mark.parametrize("fault_after_request", [False, True])
@pytest.mark.parametrize("position_feedback", ["fresh", "invalid", "stale"])
def test_automatic_heartbeat_recovery_only_unlatches_after_stability(
    reason, fault_after_request, position_feedback
):
    from concurrent.futures import Future
    from types import MethodType, SimpleNamespace
    from unittest.mock import Mock

    from catbot_supervisor.heartbeat_recovery import HeartbeatRecovery
    from catbot_supervisor.homing import ERROR_FIELDS

    axis = SimpleNamespace(
        **dict.fromkeys(ERROR_FIELDS, 0), axis_state=1, heartbeat_available=True
    )
    future = Future()
    motor = Mock()
    motor.service_is_ready.return_value = True
    motor.call_async.return_value = future
    pi = SimpleNamespace(
        settings=OperationalSettings(),
        axis_ids=tuple(range(12)),
        controller_boards={axis: axis & ~1 for axis in range(12)},
        heartbeat_recovery=HeartbeatRecovery(),
        body={"a": axis},
        names=("a",),
        positions={"a": SimpleNamespace(valid=position_feedback != "invalid")},
        positions_at=-10.0 if position_feedback == "stale" else 0.0,
        body_timeout=3.0,
        gate=SimpleNamespace(
            mode=Mode.EMERGENCY, check=Mock(return_value=True), recover=Mock()
        ),
        runner=SimpleNamespace(active=False),
        reboot_wait=None,
        recovery_deadline=None,
        recovery_generation=0,
        recovery_automatic=False,
        hold_healthy=False,
        system_reason=lambda: "",
        emergency_stopped=lambda: True,
        motor=motor,
        get_logger=lambda: Mock(),
        enter_emergency=Mock(),
    )
    pi._recover_foundation = MethodType(RpiSupervisor._recover_foundation, pi)
    pi.heartbeat_recovery.start(reason)
    RpiSupervisor._auto_recover_heartbeat(pi, 0)
    motor.call_async.assert_not_called()
    RpiSupervisor._auto_recover_heartbeat(pi, 1)
    if position_feedback != "fresh":
        motor.call_async.assert_not_called()
        return
    assert motor.call_async.call_count == 1
    assert motor.call_async.call_args.args[0].operation == "recover"
    assert not motor.call_async.call_args.args[0].actuator_names
    if fault_after_request:
        axis.axis_error_flags = 256
    future.set_result(SimpleNamespace(success=True))
    if fault_after_request:
        pi.enter_emergency.assert_called_once()
        pi.gate.recover.assert_not_called()
    else:
        pi.gate.recover.assert_called_once()
    RpiSupervisor._auto_recover_heartbeat(pi, 2)
    assert motor.call_async.call_count == 1


@pytest.mark.ros
def test_orin_system_actions_require_disarmed_or_operator_emergency():
    rclpy.init(args=["--ros-args"])
    executor = SingleThreadedExecutor()
    orin = body = None
    try:
        orin = OrinSupervisor()
        scheduled = []
        orin.system_action_runner = scheduled.append
        body = Node("system_action_test_body", use_global_arguments=False)
        status_pub = body.create_publisher(
            SupervisorStatus,
            "/rpi/supervisor/status",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        restart = body.create_client(Trigger, "/orin/supervisor/restart_ros")
        reboot = body.create_client(Trigger, "/orin/supervisor/reboot_system")
        executor.add_node(orin)
        executor.add_node(body)

        def until(predicate, timeout=10):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                if predicate():
                    return
                executor.spin_once(timeout_sec=0.01)
            raise AssertionError("condition not met")

        def call(client):
            future = client.call_async(Trigger.Request())
            until(future.done)
            return future.result()

        def publish(mode, reason="", script=""):
            status_pub.publish(
                SupervisorStatus(mode=mode, reason=reason, script=script)
            )
            until(lambda: orin.pi_mode == mode and orin.pi_script == script)

        assert restart.wait_for_service(timeout_sec=3)
        assert reboot.wait_for_service(timeout_sec=3)

        # No Pi status yet: the Orin cannot verify the robot is disarmed.
        result = call(restart)
        assert not result.success and "cannot verify" in result.message
        assert not scheduled

        publish("running", "healthy")
        result = call(restart)
        assert not result.success and "disarmed" in result.message
        assert not scheduled

        publish("idle", "recovered; explicit startup required")
        result = call(restart)
        assert result.success and scheduled == ["restart_ros"]

        # The latch refuses a second action while the first is pending.
        result = call(reboot)
        assert not result.success and "already scheduled" in result.message

        # A non-operator emergency is not a safe state either.
        orin.system_action_pending = ""
        publish("emergency", "Orin heartbeat lost")
        result = call(reboot)
        assert not result.success and "non-operator" in result.message

        publish("emergency", "operator emergency")
        result = call(reboot)
        assert result.success and scheduled == ["restart_ros", "reboot_system"]
    finally:
        for node in (orin, body):
            if node is not None:
                executor.remove_node(node)
                node.destroy_node()
        rclpy.shutdown()


@contextmanager
def enable_rig(extra_args=()):
    """Pi supervisor with doubled Foundation and Orin, for one-press RUN.

    The Orin double is a heartbeat/action publisher plus a SupervisorJob
    service whose policy state the test drives directly; the Foundation
    double arms every axis, so the rig boots to idle and the clear_errors
    script leaves it holding, ready for run().
    """
    names = json.loads((FIXTURES / "contract.json").read_text())["mapping"][
        "actuator_names"
    ]
    rclpy.init(
        args=[
            "--ros-args",
            "-p",
            "actuator_names:=" + json.dumps(names),
            *extra_args,
        ]
    )
    executor = SingleThreadedExecutor()
    pi = body = orin = None
    rig = SimpleNamespace(
        names=names, job_requests=[], job_fail_start=False, received=[]
    )
    policy = {"present": False, "ready": False, "stream": False, "generation": 0}
    rig.policy = policy
    try:
        pi = RpiSupervisor()
        rig.pi = pi
        good = {
            "errors": [],
            "interface_state": "up",
            "temperature_c": 50.0,
            "system_cpu_headroom_percent": 80.0,
            "foundation_cpu_percent_one_core": 10.0,
        }
        pi.health.sample = lambda now: dict(good)
        pi.health_sample = dict(good)
        body = Node("enable_rig_body", use_global_arguments=False)
        states = dict.fromkeys(names, 1)

        def motor(request, response):
            for name in request.actuator_names or names:
                if request.operation in ("idle", "emergency", "fault_stop"):
                    states[name] = 1
                elif request.operation == "state":
                    states[name] = request.state
            response.success, response.message = True, "sent"
            return response

        body.create_service(MotorCommand, "/body/control/motor", motor)
        state_pub = body.create_publisher(
            BodyErrorState,
            "/body/state/error",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        position_pub = body.create_publisher(
            BodyKinematicState, "/body/state/position", 1
        )
        body.create_subscription(
            ActuatorPositionCommand, "/body/control/position", rig.received.append, 1
        )

        def publish_body():
            state_pub.publish(
                BodyErrorState(
                    stamp=body.get_clock().now().to_msg(),
                    actuators=[
                        ActuatorErrorState(
                            actuator_name=name,
                            axis_id=index,
                            heartbeat_available=True,
                            ready=states[name] == 8,
                            axis_state=states[name],
                        )
                        for index, name in enumerate(names)
                    ],
                )
            )
            position_pub.publish(
                BodyKinematicState(
                    actuators=[
                        ActuatorKinematicState(
                            actuator_name=name,
                            valid=True,
                            position_degrees=0.0,
                        )
                        for name in names
                    ]
                )
            )

        body.create_timer(0.02, publish_body)
        orin = Node("enable_rig_orin", use_global_arguments=False)
        probe = {"id": 0}
        orin.create_subscription(
            UInt64,
            "/orin/supervisor/probe",
            lambda message: probe.update(id=message.data),
            1,
        )

        def starting(request):
            return request.operation in ("start", "restart") or (
                request.start and request.operation != "stop"
            )

        def job(request, response):
            rig.job_requests.append(request)
            if starting(request) and rig.job_fail_start:
                response.success, response.message = False, "Preflight failed: rig"
                return response
            if request.name == "policy":
                if starting(request):
                    policy.update(present=True, ready=False, stream=False)
                    policy["generation"] += 1
                    sequence.update(heartbeat=0, action=0)
                else:
                    policy.update(present=False, ready=False, stream=False)
            response.success, response.message = True, "accepted"
            return response

        orin.create_service(SupervisorJob, "/orin/supervisor/job", job)
        heartbeat_pub = orin.create_publisher(
            OrinHeartbeat, "/orin/supervisor/heartbeat", 1
        )
        action_pub = orin.create_publisher(PolicyAction, "/orin/policy/action", 1)
        sequence = {"heartbeat": 0, "action": 0}

        def publish_orin():
            sequence["heartbeat"] += 1
            heartbeat_pub.publish(
                OrinHeartbeat(
                    stamp=orin.get_clock().now().to_msg(),
                    session=f"enable-rig-{policy['generation']}",
                    sequence=sequence["heartbeat"],
                    action_sequence=sequence["action"],
                    probe_id=probe["id"],
                    policy_active=policy["present"]
                    and policy["ready"]
                    and policy["stream"],
                    degraded=False,
                    reason="",
                    policy_ready=policy["ready"],
                    policy_verified=policy["ready"],
                    bundle_id="a" * 64 if policy["ready"] else "",
                    load_error="",
                    preflight_passed=True,
                    preflight_reason="",
                    policy_present=policy["present"],
                )
            )
            if policy["stream"]:
                sequence["action"] += 1
                action_pub.publish(
                    PolicyAction(
                        stamp=orin.get_clock().now().to_msg(),
                        session=f"enable-rig-{policy['generation']}",
                        sequence=sequence["action"],
                        startup_hold=True,
                        command=ActuatorPositionCommand(
                            actuator_names=list(names),
                            positions_degrees=[0.0] * len(names),
                        ),
                    )
                )

        orin.create_timer(0.05, publish_orin)
        for node in (pi, body, orin):
            executor.add_node(node)
        rig.executor = executor

        def until(predicate, timeout=15):
            deadline = time.monotonic() + timeout
            while not predicate() and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.01)
            assert predicate(), pi.gate.reason + " " + pi.runner.error

        rig.until = until
        until(lambda: pi.gate.mode == Mode.IDLE)
        client = body.create_client(RunScript, "/rpi/supervisor/script")
        until(client.service_is_ready)
        future = client.call_async(RunScript.Request(name="clear_errors"))
        until(future.done)
        assert future.result().success
        body.destroy_client(client)
        until(lambda: pi.gate.mode == Mode.HOLDING)
        rig.job_requests.clear()

        def enable():
            client = body.create_client(Trigger, "/rpi/supervisor/run")
            until(client.service_is_ready)
            return client.call_async(Trigger.Request())

        rig.enable = enable
        yield rig
    finally:
        executor.shutdown()
        for node in (pi, body, orin):
            if node is not None:
                node.destroy_node()
        rclpy.shutdown()


def _is_start(request):
    return request.operation in ("start", "restart") or (
        request.start and request.operation != "stop"
    )


def _job_starts(rig):
    return [request for request in rig.job_requests if _is_start(request)]


def _job_stops(rig):
    return [request for request in rig.job_requests if not _is_start(request)]


def _spin_for(rig, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rig.executor.spin_once(timeout_sec=0.01)


@pytest.mark.ros
@pytest.mark.parametrize("already_ready", [False, True])
def test_run_restarts_episode_and_waits_for_fresh_held_action(already_ready):
    with enable_rig() as rig:
        pi = rig.pi
        if already_ready:
            rig.policy.update(present=True, ready=True, stream=True)
            rig.until(lambda: pi.orin_policy_ready)
        previous_session = pi.gate.session
        future = rig.enable()
        rig.until(lambda: len(_job_starts(rig)) == 1)
        assert _job_starts(rig)[0].operation == "restart"
        _spin_for(rig, 0.3)
        assert not future.done() and not rig.received
        assert pi.gate.mode == Mode.BOOT
        rig.policy.update(ready=True, stream=True)
        rig.until(future.done)
        assert future.result().success
        assert pi.gate.session != previous_session
        rig.until(lambda: len(rig.received) >= 3)
        assert list(rig.received[0].positions_degrees) == [0.0] * len(rig.names)


@pytest.mark.ros
def test_run_restarts_an_existing_starting_episode():
    with enable_rig() as rig:
        rig.policy.update(present=True)
        rig.until(lambda: rig.pi.orin_policy_present)
        future = rig.enable()
        rig.until(lambda: len(_job_starts(rig)) == 1)
        assert not future.done() and not rig.received
        rig.policy.update(ready=True, stream=True)
        rig.until(future.done)
        assert future.result().success


@pytest.mark.ros
def test_run_readiness_timeout_fails_closed_without_a_readiness_latch():
    with enable_rig(["-p", "policy_startup_timeout_seconds:=2.0"]) as rig:
        future = rig.enable()
        rig.until(future.done)
        assert not future.result().success
        assert "timed out" in future.result().message
        assert rig.pi.policy_enable is None
        assert rig.pi.gate.mode == Mode.HOLDING and not rig.received
        rig.until(lambda: _job_stops(rig))


@pytest.mark.ros
@pytest.mark.parametrize("operation", ["idle", "policy_stop", "emergency"])
def test_operator_cancel_cannot_be_resurrected_by_late_readiness(operation):
    with enable_rig() as rig:
        future = rig.enable()
        rig.until(lambda: len(_job_starts(rig)) == 1)
        response = getattr(rig.pi, operation)(Trigger.Request(), Trigger.Response())
        assert response.success
        rig.until(future.done)
        assert not future.result().success
        if operation == "emergency":
            rig.until(lambda: not rig.pi.runner.active)
        rig.policy.update(present=True, ready=True, stream=True)
        _spin_for(rig, 0.4)
        assert not rig.received
        assert rig.pi.gate.mode == (
            Mode.EMERGENCY if operation == "emergency" else Mode.HOLDING
        )


@pytest.mark.ros
def test_run_job_start_failure_fails_closed():
    with enable_rig() as rig:
        rig.job_fail_start = True
        future = rig.enable()
        rig.until(future.done)
        assert not future.result().success
        assert "Preflight failed: rig" in future.result().message
        assert rig.pi.gate.mode == Mode.HOLDING and not rig.received


def test_pi_launch_passes_profile_to_foundation_and_uses_its_axis_order(monkeypatch):
    import importlib.util

    from catbot_supervisor.rpi_configuration import RPI_DEFAULTS
    from foundation.configuration import FOUNDATION_DEFAULTS
    from launch import LaunchContext
    from mapping_fixture import profile_values

    from catbot_description import ACTION_NAMES, load_profile, to_mapping

    profile = profile_values()
    profile["foundation"] = {
        "can_bus": {joint["mc"]["bus"]: {} for joint in profile["joints"].values()}
    }
    for i, joint in enumerate(profile["joints"].values()):
        joint["mc"]["axisID"] = i + 20
        joint["mc"]["controller_reboot_axis"] = (i // 2) * 2 + 20
    profile = load_profile(profile)
    description = json.dumps(profile)
    spec = importlib.util.spec_from_file_location(
        "pi_profile_launch", Path(__file__).parents[1] / "launch/rpi.launch.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, "Node", lambda **kwargs: kwargs)
    context = LaunchContext()
    context.launch_configurations.update(
        {
            key: str(value)
            for key, value in {**RPI_DEFAULTS, **FOUNDATION_DEFAULTS}.items()
        }
    )
    context.launch_configurations.update(
        robot_description=description,
        mapping_file="/must-not-read-legacy-mapping.json",
        hardware_config_file="",
        protocol_config_file="",
        network_interface="eth0",
        foundation_pid="0",
    )
    foundation, supervisor = module.nodes(context)
    parameters = foundation["parameters"][0]
    assert parameters["robot_description"].evaluate(context) == description
    assert parameters["hardware_config_file"] == ""
    parameters = supervisor["parameters"][0]
    assert parameters["actuator_names"] == to_mapping(profile)["actuator_names"]
    assert parameters["actuator_axis_ids"] == [
        profile["joints"][name]["mc"]["axisID"] for name in ACTION_NAMES
    ]
    assert parameters["controller_reboot_axes"] == [
        profile["joints"][name]["mc"]["controller_reboot_axis"] for name in ACTION_NAMES
    ]
