"""Orin policy lifecycle, resource telemetry and preflight; Pi owns robot modes."""

import json
import math
import shutil
import subprocess
import sys
import time
import uuid
from pathlib import Path

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String, UInt64
from std_srvs.srv import Trigger

from catbot_interfaces.msg import (
    ClockProbe,
    ClockReply,
    GroundTrackerStatus,
    OrinHeartbeat,
    OrinTelemetry,
    PolicyAction,
    PolicyReady,
    SupervisorStatus,
)
from catbot_interfaces.srv import GetSupervisorStatus, SupervisorJob
from catbot_supervisor.configuration import ORIN_DEFAULTS
from catbot_supervisor.ground_status import GroundStatus
from catbot_supervisor.jobs import STOP_ESCALATION_TIMEOUT, Jobs
from catbot_supervisor.offline import OfflineQueue
from catbot_supervisor.preflight import (
    BOOT_GRACE_SECONDS,
    ClockMonitor,
    ComputeProbe,
    compute_warning,
    name_ground_acquisition,
    pi_lease_lost,
    pi_link_status,
    policy_lifecycle,
    recording_auto_start_reason,
    seconds,
    verdict,
    wait_out_refusal,
)
from catbot_supervisor.system_control import (
    ACTION_DELAY,
    SERVICE_UNIT,
    schedule_system_action,
    system_action_refusal,
)
from catbot_supervisor.telemetry import Resources

# A policy stop service call waits for the process to actually exit and be
# reaped: the full SIGINT -> SIGTERM -> SIGKILL escalation plus margin.
POLICY_STOP_TIMEOUT = STOP_ESCALATION_TIMEOUT + 3.0


class OrinSupervisor(Node):
    def __init__(self):
        super().__init__("orin_supervisor")
        # Boot-grace reference for the Pi lease: before the first probe
        # or status arrives, the Pi is waiting, not lost, until this
        # much time has passed since supervisor start.
        self.boot_at = time.monotonic()

        def param(name, default):
            return self.declare_parameter(name, ORIN_DEFAULTS.get(name, default)).value

        # catbot_policy is owned by catbot-orin and present only in the
        # Orin workspace; import lazily so this module stays importable
        # (and unit-testable) in the Pi/Catbot tree without it.
        from catbot_policy.configuration import POLICY_DEFAULTS

        self.policy_parameters = {
            name: param(name, value)
            for name, value in POLICY_DEFAULTS.items()
            if name != "simulation_mode"
        }
        self.simulation_mode = bool(param("simulation_mode", False))
        self.operator_cmd_topic = str(param("operator_cmd_topic", "/policy/cmd_vel"))
        self.ground = GroundStatus(bool(param("ground_status_enabled", False)))
        self.ground_publisher = self.create_publisher(
            GroundTrackerStatus,
            "/orin/supervisor/ground/status",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(
            String,
            "/camera/ground/status",
            self.ground_status,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.timeout = float(param("action_timeout", 0.5))
        self.lease_timeout = float(param("pi_lease_timeout", 1.0))
        self.start_wait_timeout = float(param("policy_start_wait_timeout", 5.0))
        self.max_temperature = float(param("max_temperature_c", 80.0))
        self.min_disk = int(param("min_disk_free_bytes", 1073741824))
        if (
            not all(
                math.isfinite(v) and v > 0
                for v in (
                    self.timeout,
                    self.lease_timeout,
                    self.max_temperature,
                    self.start_wait_timeout,
                )
            )
            or self.min_disk < 0
        ):
            raise ValueError("Invalid Orin preflight limits")
        self.clock = ClockMonitor(float(param("clock_tolerance", 0.05)))
        self.clock_sequence = time.monotonic_ns()
        self.resources = Resources(
            str(param("disk_path", "/")),
            Path(str(param("resource_proc_root", "/proc"))),
            Path(str(param("resource_sys_root", "/sys"))),
        )
        self.resource_sample = None
        self.compute = ComputeProbe(
            self.policy_parameters, float(param("compute_probe_timeout", 30.0))
        )
        self.tags = {
            "run_id": str(param("supervisor_run_id", ""))
            or str(self.policy_parameters["run_id"])
            or uuid.uuid4().hex,
            "scenario": str(param("scenario", "unspecified")),
            "git_commit": str(param("git_commit", "")),
        }
        if not self.tags["git_commit"]:
            try:
                self.tags["git_commit"] = subprocess.run(
                    ["git", "rev-parse", "HEAD"],
                    capture_output=True,
                    text=True,
                    timeout=2,
                    check=True,
                ).stdout.strip()
            except (OSError, subprocess.SubprocessError):
                self.tags["git_commit"] = "unknown"
        commands = json.loads(str(param("jobs_json", "{}")))
        if not isinstance(commands, dict) or "policy" in commands:
            raise ValueError("jobs_json must be an object; policy is reserved")
        offline_commands = json.loads(str(param("offline_jobs_json", "{}")))
        if (
            not isinstance(offline_commands, dict)
            or set(offline_commands) & set(commands)
            or "policy" in offline_commands
        ):
            raise ValueError("offline job names must be distinct from managed jobs")
        # Validate raw argv before wrapping it in the resource envelope.
        Jobs(offline_commands)
        self.offline = OfflineQueue(
            {
                name: [
                    sys.executable,
                    "-m",
                    "catbot_supervisor.offline_worker",
                    "--",
                    *argv,
                ]
                for name, argv in offline_commands.items()
            }
        )
        self.last_start_failure = None
        self.pi_status_sample = None
        # Latched for the node's lifetime: a scheduled action takes this
        # node (restart) or the whole machine (reboot) down, so a second
        # request can never be legitimate.
        self.system_action_pending = ""
        self.system_action_runner = schedule_system_action
        self.create_subscription(
            SupervisorStatus, "/rpi/supervisor/status", self.pi_status, 1
        )
        self.recording_root = str(
            param("recording_directory", "~/.local/share/catbot/recordings")
        )
        self.recording_topics = list(
            param(
                "recording_topics",
                [
                    "/policy/feedback",
                    "/policy/metrics",
                    "/policy/recording/status",
                    "/orin/policy/action",
                    "/rpi/supervisor/action_ack",
                    "/tf",
                    "/tf_static",
                    "/diagnostics",
                    "/body/state/error",
                    "/zed/zed_node/imu/data",
                    "/zed/zed_node/odom",
                    "/body/state/position",
                    "/parameter_events",
                    "/orin/supervisor/telemetry",
                    "/rpi/supervisor/status",
                ],
            )
        )
        # One capture session folder per run, claimed by the policy job
        # (source journal) and the recording job (MCAP bag) alike.
        from catbot_policy.recording import SharedCapture

        self.capture = SharedCapture(self.recording_root)
        self.recording_auto_start = bool(param("recording_auto_start", True))
        self.recording_auto_suppressed = False
        self.recording_attempt_at = float("-inf")
        if "recording" in commands or "recording" in offline_commands:
            raise ValueError("recording is a reserved managed job")
        commands["recording"] = ["ros2", "bag", "record", "-s", "mcap"]
        self.operator = str(param("operator", ""))
        self.session = uuid.uuid4().hex
        self.policy_ready = self.policy_verified = False
        self.policy_started_at = self.policy_ready_at = None
        self.bundle_id = self.load_error = ""
        self.probe_id = self.sequence = self.action_sequence = 0
        self.action_at = self.probe_at = None
        self.jobs = Jobs(
            {**commands, "policy": self.policy_command()},
            before_start=self.before_start,
        )
        self.publisher = self.create_publisher(
            OrinHeartbeat, "/orin/supervisor/heartbeat", 1
        )
        self.telemetry = self.create_publisher(
            OrinTelemetry, "/orin/supervisor/telemetry", 1
        )
        self.clock_publisher = self.create_publisher(
            ClockProbe, "/orin/supervisor/clock_probe", 1
        )
        self.create_subscription(
            ClockReply, "/rpi/supervisor/clock_reply", self.clock_reply, 1
        )
        self.create_subscription(UInt64, "/orin/supervisor/probe", self.probe, 1)
        self.create_subscription(PolicyAction, "/orin/policy/action", self.action, 1)
        self.create_subscription(
            PolicyReady,
            "/orin/policy/ready",
            self.readiness,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        # The job service waits for policy stop completion, so it runs on
        # its own callback group under the multi-threaded executor: the
        # timer-driven tick (and heartbeat) keeps running while it waits.
        self.job_callback_group = MutuallyExclusiveCallbackGroup()
        self.create_service(
            SupervisorJob,
            "/orin/supervisor/job",
            self.job,
            callback_group=self.job_callback_group,
        )
        self.create_service(Trigger, "/orin/supervisor/restart_ros", self.restart_ros)
        self.create_service(
            Trigger, "/orin/supervisor/reboot_system", self.reboot_system
        )
        self.create_service(
            GetSupervisorStatus, "/orin/supervisor/get_status", self.get_status
        )
        self.create_timer(0.05, self.tick)
        self.create_timer(0.25, self.clock_probe)
        self.create_timer(1.0, self.sample_resources)
        self.sample_resources()
        self.compute.start(time.monotonic())

    def policy_command(self):
        command = ["ros2", "run", "catbot_policy", "policy", "--ros-args"]
        command += ["-r", "/policy/cmd_vel:=" + self.operator_cmd_topic]
        parameters = {
            **self.policy_parameters,
            "action_session": self.session,
            "recording_directory": self.recording_root,
            "recording_session_directory": (
                str(self.capture.path) if self.capture.path is not None else ""
            ),
            "simulation_mode": self.simulation_mode,
            "supervised_actions": True,
            "require_provider_contract": True,
            "provider_contract_topic": "/policy/contract",
        }
        for name, value in parameters.items():
            command += ["-p", f"{name}:={json.dumps(value)}"]
        return command

    def ground_status(self, message):
        self.ground.receive(message.data, time.monotonic())

    def pi_status_snapshot(self):
        result = pi_link_status(self.probe_at, time.monotonic(), self.lease_timeout)
        message = self.current_pi_status()
        result.update(
            status_available=message is not None,
            mode="unknown" if message is None else message.mode,
            mode_reason="Pi status unavailable or stale"
            if message is None
            else message.reason,
            script="" if message is None else message.script,
        )
        return result

    def preflight_reason(self):
        pi = self.pi_status_snapshot()
        if not pi["available"]:
            return pi["reason"]
        return verdict(
            self.resource_sample,
            self.clock,
            self.compute,
            time.monotonic(),
            self.max_temperature,
            self.min_disk,
        )

    def pi_status_waiting(self):
        """No Pi status has ever arrived and the boot grace is running."""
        return (
            self.pi_status_sample is None
            and time.monotonic() - self.boot_at <= BOOT_GRACE_SECONDS
        )

    def policy_start_reason(self):
        if self.simulation_mode:
            return ""
        message = self.current_pi_status()
        if message is None:
            if self.pi_status_waiting():
                return "Pi hardware readiness unavailable: waiting for first Pi status"
            return "Pi hardware readiness stale"
        if not message.hardware_ready:
            return message.hardware_readiness_reason or "Pi hardware not ready"
        try:
            from catbot_policy.artifacts import resolve_downloaded
            from catbot_policy.startup import startup_pose_reason

            from catbot_description import resolve_mapping

            parameters = self.policy_parameters
            bundle = parameters["policy_bundle"]
            if parameters["run_id"] or parameters["checkpoint"] or not bundle:
                bundle = (
                    resolve_downloaded(
                        parameters["policy_artifacts_directory"],
                        parameters["run_id"],
                        parameters["checkpoint"],
                        entity=parameters["policy_entity"],
                        project=parameters["policy_project"],
                    )
                    / "bundle"
                )
            metadata = json.loads(
                (Path(bundle).expanduser() / "policy.json").read_text()
            )
            mapping, _ = resolve_mapping(
                parameters["mapping_file"],
                parameters["robot_profile"],
                parameters["robot_calibration"],
                parameters["robot_description"],
            )
            return startup_pose_reason(
                metadata["policy_contract"],
                mapping,
                {
                    p.actuator_name: p.position_degrees
                    for p in message.actuator_positions
                    if p.valid
                },
            )
        except (OSError, ValueError, KeyError, TypeError, IndexError) as error:
            return "Cannot validate policy startup pose: " + str(error)

    def require_policy_start(self):
        reason = self.policy_start_reason()
        if reason:
            raise ValueError(reason)

    def start_gate_refusal(self, name):
        """The refusal a job start would raise right now, or "" to allow it.

        Gate order and message forms match the checks this replaces:
        the policy-start and lease reasons verbatim, the preflight
        reason prefixed.
        """
        if name == "policy":
            reason = self.policy_start_reason()
            if reason:
                return reason
        reason = self.preflight_reason()
        if reason:
            return "Preflight failed: " + reason
        if pi_lease_lost(
            self.probe_at, time.monotonic(), self.lease_timeout, self.boot_at
        ):
            return self.pi_status_snapshot()["reason"]
        return ""

    def wait_for_start_gates(self, name):
        """Re-sample the start gates briefly before refusing a job start.

        Startup races (DDS discovery, the first Pi probe/status, the
        clock exchange) resolve in seconds, and the Pi's start script
        already budgets far longer for the call, so the job service
        waits out the transient instead of failing on the first
        instantaneous sample. Instantaneous checks still guard the
        paths that cannot block (before_start, the tick).
        """
        return wait_out_refusal(
            lambda: self.start_gate_refusal(name),
            self.start_wait_timeout,
            clock=time.monotonic,
            sleep=time.sleep,
        )

    def before_start(self, name):
        now = time.monotonic()
        if name == "policy":
            self.require_policy_start()
            self.offline.tick(now, idle=False)
            if self.offline.jobs.children:
                raise ValueError("Offline processes are stopping; retry after cleanup")
        if pi_lease_lost(self.probe_at, now, self.lease_timeout, self.boot_at):
            raise ValueError(self.pi_status_snapshot()["reason"])
        reason = self.preflight_reason()
        if reason:
            raise ValueError("Preflight failed: " + reason)
        if name == "recording":
            recorder = self.capture.claim(
                "recording",
                {
                    **self.tags,
                    "operator": self.operator,
                    "policy_bundle_id": self.bundle_id,
                    "configuration": self.policy_parameters,
                    "clock": self.clock.status(now),
                },
            )
            self.jobs.commands[name] = recorder.mcap_command(self.recording_topics)
        if name == "policy":
            # Claim (or mint) the shared capture session before building
            # the policy command so the journal attaches to the same
            # folder the recording job writes its MCAP bag into. The
            # bundle id is not known yet; the recording claim merges it
            # into the session metadata when it starts.
            self.capture.claim(
                "policy",
                {
                    **self.tags,
                    "operator": self.operator,
                    "configuration": self.policy_parameters,
                },
            )
            self.session = uuid.uuid4().hex
            self.sequence = self.action_sequence = 0
            self.action_at = None
            self.policy_ready = self.policy_verified = False
            self.policy_started_at = now
            self.policy_ready_at = None
            self.bundle_id, self.load_error = "", "loading"
            self.jobs.commands["policy"] = self.policy_command()

    def recording_disk_ready(self):
        probe = Path(self.recording_root).expanduser()
        while not probe.exists() and probe.parent != probe:
            probe = probe.parent
        return shutil.disk_usage(probe).free >= self.min_disk

    def clock_probe(self):
        self.clock_sequence += 1
        stamp = self.get_clock().now().to_msg()
        self.clock.sent(self.clock_sequence, seconds(stamp), time.monotonic())
        self.clock_publisher.publish(ClockProbe(id=self.clock_sequence, stamp=stamp))

    def clock_reply(self, message):
        self.clock.reply(
            message.id,
            seconds(message.origin_stamp),
            seconds(message.received_stamp),
            seconds(message.reply_stamp),
            self.get_clock().now().nanoseconds * 1e-9,
            time.monotonic(),
        )

    def pi_status(self, message):
        self.pi_status_sample = (message, time.monotonic())

    def current_pi_status(self):
        sample = self.pi_status_sample
        if (
            sample is None
            or not 0 <= time.monotonic() - sample[1] <= self.lease_timeout
        ):
            return None
        return sample[0]

    @property
    def pi_status_at(self):
        return None if self.pi_status_sample is None else self.pi_status_sample[1]

    @property
    def pi_hardware_reason(self):
        message = self.current_pi_status()
        if message is None:
            if self.pi_status_waiting():
                return "Pi hardware readiness unavailable: waiting for first Pi status"
            return "Pi hardware readiness stale"
        return (
            ""
            if message.hardware_ready
            else message.hardware_readiness_reason or "Pi hardware not ready"
        )

    @property
    def pi_positions(self):
        message = self.current_pi_status()
        return (
            {}
            if message is None
            else {
                p.actuator_name: p.position_degrees
                for p in message.actuator_positions
                if p.valid
            }
        )

    @property
    def pi_mode(self):
        message = self.current_pi_status()
        return "unknown" if message is None else message.mode

    @property
    def pi_reason(self):
        message = self.current_pi_status()
        return "Pi status unavailable or stale" if message is None else message.reason

    @property
    def pi_script(self):
        message = self.current_pi_status()
        return "" if message is None else message.script

    def system_action(self, action, response):
        if self.system_action_pending:
            response.success = False
            response.message = (
                f"System action {self.system_action_pending} already scheduled"
            )
            return response
        sample = self.pi_status_sample
        message = None if sample is None else sample[0]
        age = None if sample is None else time.monotonic() - sample[1]
        refusal = system_action_refusal(
            "" if message is None else message.mode,
            "" if message is None else message.reason,
            "" if message is None else message.script,
            age,
            self.lease_timeout,
        )
        if refusal:
            response.success, response.message = False, refusal
            return response
        try:
            self.system_action_runner(action)
        except ValueError as error:
            response.success, response.message = False, str(error)
            return response
        self.system_action_pending = action
        target = (
            f"systemd unit {SERVICE_UNIT} restart"
            if action == "restart_ros"
            else "Orin machine reboot"
        )
        self.get_logger().warning(
            f"System action scheduled by service call: {target} "
            f"in {ACTION_DELAY} (Pi mode {self.pi_mode!r}, "
            f"reason {self.pi_reason!r})"
        )
        response.success = True
        response.message = (
            f"{target} scheduled in {ACTION_DELAY}; "
            "the system comes back in its disarmed boot state"
        )
        return response

    def restart_ros(self, request, response):
        return self.system_action("restart_ros", response)

    def reboot_system(self, request, response):
        return self.system_action("reboot_system", response)

    def probe(self, message):
        self.probe_id, self.probe_at = message.data, time.monotonic()

    def readiness(self, message):
        if message.session != self.session or not self.jobs.running("policy"):
            return
        valid_hash = len(message.bundle_id) == 64 and all(
            c in "0123456789abcdef" for c in message.bundle_id
        )
        was_ready = self.policy_ready
        self.policy_verified = bool(message.verified and valid_hash)
        self.policy_ready = bool(message.ready and self.policy_verified)
        if self.policy_ready and not was_ready:
            self.policy_ready_at = time.monotonic()
        elif not self.policy_ready:
            self.policy_ready_at = None
        self.bundle_id = message.bundle_id if self.policy_verified else ""
        self.load_error = (
            "" if self.policy_ready else message.detail or "policy bundle not verified"
        )

    def current_policy_lifecycle(self, now):
        """The single lifecycle derivation behind heartbeat and get_status."""
        return name_ground_acquisition(
            self._policy_lifecycle(now), self.ground.status(now)
        )

    def _policy_lifecycle(self, now):
        return policy_lifecycle(
            present="policy" in self.jobs.children or "policy" in self.jobs.pending,
            stopping="policy" in self.jobs.stopping,
            pending="policy" in self.jobs.pending,
            error=self.jobs.errors.get("policy", ""),
            ready=self.policy_ready,
            action_at=self.action_at,
            started_at=self.policy_started_at,
            ready_at=self.policy_ready_at,
            now=now,
            timeout=self.timeout,
        )

    def action(self, message):
        if message.session == self.session and message.sequence > self.action_sequence:
            self.action_sequence, self.action_at = message.sequence, time.monotonic()

    def job(self, request, response):
        try:
            operation = request.operation or ("start" if request.start else "stop")
            if request.name == "policy" and operation == "clear_errors":
                self.jobs.errors.pop("policy", None)
                response.success, response.message = (
                    True,
                    "Policy job error cleared; explicit start required",
                )
                return response
            if operation not in ("start", "stop", "restart"):
                raise ValueError("Operation must be start, stop, or restart")
            if request.name in self.offline.jobs.commands:
                if operation == "stop":
                    self.offline.cancel(request.name, time.monotonic())
                else:
                    if self.jobs.children.get("policy") is not None:
                        raise ValueError("Offline work requires policy stopped")
                    self.offline.enqueue(request.name)
                response.success, response.message = True, "offline request accepted"
                return response
            self.jobs.validate_name(request.name)
            if operation != "stop":
                refusal = self.wait_for_start_gates(request.name)
                if refusal:
                    raise ValueError(refusal)
            if request.name == "policy" and operation == "stop":
                # The stop call ends when the policy has actually stopped:
                # wait_stopped drives the escalation/reaping tick from
                # this service thread while the timer tick (heartbeat)
                # keeps running on its own executor thread.
                self.jobs.stop("policy", time.monotonic())
                if not self.jobs.wait_stopped("policy", POLICY_STOP_TIMEOUT):
                    response.success = False
                    response.message = (
                        "policy is still stopping; query get_status for completion"
                    )
                    return response
                self.policy_ready = self.policy_verified = False
                self.policy_started_at = self.policy_ready_at = None
                self.load_error = self.bundle_id = ""
                self.jobs.errors.pop("policy", None)
                response.success, response.message = True, "policy stopped"
                return response
            if request.name == "policy" and operation == "restart":
                previous_pid = self.jobs.status("policy")["policy"]["pid"]
                self.jobs.restart("policy", time.monotonic())
                if previous_pid is not None and not self.jobs.wait_until(
                    lambda: self.jobs.status("policy")["policy"]["pid"] != previous_pid,
                    POLICY_STOP_TIMEOUT,
                ):
                    response.success = False
                    response.message = (
                        "policy restart is still stopping the previous process; "
                        "query get_status for completion"
                    )
                    return response
                response.success, response.message = (
                    True,
                    (
                        "policy restarting; previous process stopped"
                        if previous_pid is not None
                        else "policy starting"
                    ),
                )
                return response
            getattr(self.jobs, operation)(request.name, time.monotonic())
            if request.name == "recording":
                # An operator stop latches the auto-start off until an
                # operator start (or a supervisor restart) re-arms it.
                self.recording_auto_suppressed = operation == "stop"
            response.success, response.message = (
                True,
                "accepted; query get_status for completion",
            )
        except (ValueError, OSError) as error:
            if request.name == "policy" and operation in ("start", "restart"):
                self.last_start_failure = {
                    "message": str(error),
                    "time_unix_seconds": time.time(),
                }
            response.success, response.message = False, str(error)
        return response

    def get_status(self, request, response):
        try:
            lifecycle = self.current_policy_lifecycle(time.monotonic())
            value = {
                "version": 1,
                "jobs": self.jobs.status(request.name)
                if request.name not in self.offline.jobs.commands
                else {},
                "offline": self.offline.status(),
                "pi": self.pi_status_snapshot(),
                "system_action_pending": self.system_action_pending,
                "policy": {
                    "state": lifecycle["state"],
                    "job_state": self.jobs.status("policy")["policy"]["state"],
                    "active": lifecycle["active"],
                    "present": lifecycle["present"],
                    "session": self.session,
                    "ready": self.policy_ready and self.jobs.running("policy"),
                    "verified": self.policy_verified,
                    "bundle_id": self.bundle_id,
                    "load_error": self.load_error if lifecycle["present"] else "",
                    "startup_error": "",
                    "last_start_failure": self.last_start_failure,
                    "hardware_readiness_reason": self.pi_hardware_reason,
                },
                "capture": {
                    "directory": (
                        str(self.capture.path) if self.capture.path is not None else ""
                    ),
                    "claims": sorted(self.capture.claims),
                },
                "preflight": {
                    "passed": not self.preflight_reason(),
                    "reason": self.preflight_reason(),
                },
                "clock": self.clock.status(time.monotonic()),
                "tags": self.tags,
                "resources": self.resource_sample,
                "ground": self.ground.status(time.monotonic()),
            }
            response.status_json = json.dumps(value, allow_nan=False)
            response.success, response.message = True, "status"
        except ValueError as error:
            response.success, response.message = False, str(error)
        return response

    def sample_resources(self):
        ground = self.ground.status(time.monotonic())
        self.ground_publisher.publish(
            GroundTrackerStatus(
                stamp=self.get_clock().now().to_msg(),
                enabled=ground["enabled"],
                state=ground["state"],
                confidence_percent=float(ground["confidence_percent"])
                if ground["confidence_percent"] is not None
                else math.nan,
                correction_cm=float(ground["correction_cm"])
                if ground["correction_cm"] is not None
                else math.nan,
                error=ground["error"],
                detail=ground.get("detail", ""),
                using_previous_correction=ground.get(
                    "using_previous_correction", False
                ),
                operator_cmd_overridden=ground.get("operator_cmd_overridden", False),
                source_age_seconds=ground.get("source_age_seconds")
                if ground.get("source_age_seconds") is not None
                else math.nan,
                obstruction_seconds=float(ground.get("obstruction_seconds", 0.0)),
            )
        )
        self.resource_sample = self.resources.sample()
        sample = self.resource_sample
        clock_status = self.clock.status(time.monotonic())
        self.telemetry.publish(
            OrinTelemetry(
                stamp=self.get_clock().now().to_msg(),
                cpu_percent=sample["cpu_percent"]
                if sample["cpu_percent"] is not None
                else math.nan,
                gpu_percent=sample["gpu_percent"]
                if sample["gpu_percent"] is not None
                else math.nan,
                temperature_c=sample["temperature_c"]
                if sample["temperature_c"] is not None
                else math.nan,
                memory_used_bytes=sample["memory_used_bytes"],
                memory_total_bytes=sample["memory_total_bytes"],
                disk_free_bytes=sample["disk_free_bytes"],
                disk_total_bytes=sample["disk_total_bytes"],
                resources_valid=not bool(sample["errors"]),
                gpu_available=sample["gpu_percent"] is not None,
                bundle_id=self.bundle_id,
                detail="; ".join(sample["errors"]),
                clock_available=clock_status["offset_seconds"] is not None,
                clock_offset_ms=clock_status["offset_seconds"] * 1000
                if clock_status["offset_seconds"] is not None
                else math.nan,
                clock_uncertainty_ms=clock_status["uncertainty_seconds"] * 1000
                if clock_status["uncertainty_seconds"] is not None
                else math.nan,
                clock_bound_ms=clock_status["bound_seconds"] * 1000
                if clock_status["bound_seconds"] is not None
                else math.nan,
                **self.tags,
            )
        )

    def tick(self):
        now = time.monotonic()
        clock_status = self.clock.status(now)
        if (
            clock_status["warning"]
            and now - getattr(self, "clock_warning_at", float("-inf")) >= 30.0
        ):
            self.get_logger().warning(
                "Pi clock offset {:.3f} ms, uncertainty {:.3f} ms, bound {:.3f} ms".format(
                    clock_status["offset_seconds"] * 1000,
                    clock_status["uncertainty_seconds"] * 1000,
                    clock_status["bound_seconds"] * 1000,
                )
            )
            self.clock_warning_at = now
        self.compute.tick(now)
        warning = compute_warning(self.resource_sample, self.compute)
        if warning and (
            not getattr(self, "last_compute_warning", "")
            or now - getattr(self, "compute_warning_at", float("-inf")) >= 30.0
        ):
            self.get_logger().warning("Compute advisory: " + warning)
            self.compute_warning_at = now
        self.last_compute_warning = warning
        lease_lost = pi_lease_lost(self.probe_at, now, self.lease_timeout, self.boot_at)
        if lease_lost:
            for name in self.jobs.commands:
                self.jobs.stop(name, now)
        if (
            "recording" in self.capture.claims
            and self.capture.path is not None
            and shutil.disk_usage(self.capture.path).free < self.min_disk
        ):
            self.jobs.stop("recording", now)
        self.jobs.tick(now)
        # Release each capture claim once its job has actually stopped
        # (a pending restart keeps its claim); the session folder is
        # marked complete when the last claim goes.
        for name in ("policy", "recording"):
            if name in self.capture.claims and self.jobs.is_stopped(name):
                self.capture.release(name)
        pi = self.current_pi_status()
        self.offline.tick(
            now,
            idle=not lease_lost
            and pi is not None
            and pi.mode == "idle"
            and not pi.script
            and "policy" not in self.jobs.children
            and "policy" not in self.jobs.pending,
        )
        preflight = self.preflight_reason()
        if not recording_auto_start_reason(
            enabled=self.recording_auto_start,
            suppressed=self.recording_auto_suppressed,
            active="recording" in self.capture.claims
            or "recording" in self.jobs.children
            or "recording" in self.jobs.pending,
            policy_active="policy" in self.jobs.children,
            lease_lost=lease_lost,
            preflight_reason=preflight,
            disk_ready=self.recording_disk_ready(),
            attempt_age=now - self.recording_attempt_at,
        ):
            self.recording_attempt_at = now
            try:
                self.jobs.start("recording", now)
            except (ValueError, OSError):
                # before_start re-checks the lease and preflight; losing
                # that race must not take the tick down with it. The
                # attempt timestamp bounds the retry rate.
                pass
        if not self.jobs.running("policy"):
            self.policy_ready = False
            if self.load_error in ("", "loading"):
                self.load_error = self.jobs.errors.get("policy", self.load_error)
        lifecycle = self.current_policy_lifecycle(now)
        reason = self.pi_status_snapshot()["reason"] if lease_lost else preflight
        if not reason:
            reason = lifecycle["fault"]
        self.sequence += 1
        self.publisher.publish(
            OrinHeartbeat(
                stamp=self.get_clock().now().to_msg(),
                session=self.session,
                sequence=self.sequence,
                action_sequence=self.action_sequence,
                probe_id=self.probe_id,
                policy_active=lifecycle["active"],
                degraded=bool(reason),
                reason=reason or lifecycle["detail"],
                policy_ready=self.policy_ready,
                policy_verified=self.policy_verified,
                bundle_id=self.bundle_id,
                load_error=self.load_error if lifecycle["present"] else "",
                preflight_passed=not bool(preflight),
                preflight_reason=preflight,
                policy_present=lifecycle["present"],
            )
        )

    def destroy_node(self):
        self.compute.close()
        self.offline.close()
        self.jobs.close()
        self.capture.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = OrinSupervisor()
        # Multi-threaded so the job service can wait for policy stop
        # completion on its own callback group without stalling the
        # timer-driven heartbeat tick.
        rclpy.spin(node, executor=MultiThreadedExecutor())
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
