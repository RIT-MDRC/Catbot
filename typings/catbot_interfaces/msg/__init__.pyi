"""Type declarations matching the messages in ``src/catbot_interfaces/msg``."""

from builtin_interfaces.msg import Time

class ActuatorErrorState:
    actuator_name: str
    axis_id: int
    heartbeat_available: bool
    heartbeat_monotonic_seconds: float
    ready: bool
    axis_state: int
    axis_error_flags: int
    axis_error_messages: list[str]
    motor_error_flags: int
    motor_error_messages: list[str]
    encoder_error_flags: int
    encoder_error_messages: list[str]
    sensorless_error_flags: int
    sensorless_error_messages: list[str]
    controller_error_flags: int
    controller_error_messages: list[str]
    def __init__(self, **kwargs: object) -> None: ...

class ActuatorKinematicState:
    actuator_name: str
    axis_id: int
    valid: bool
    position_degrees: float
    velocity_degrees_per_second: float
    def __init__(self, **kwargs: object) -> None: ...

class ActuatorPositionCommand:
    actuator_names: list[str]
    positions_degrees: list[float]
    def __init__(self, **kwargs: object) -> None: ...

class BodyErrorState:
    stamp: Time
    actuators: list[ActuatorErrorState]
    def __init__(self, **kwargs: object) -> None: ...

class BodyKinematicState:
    stamp: Time
    actuators: list[ActuatorKinematicState]
    def __init__(self, **kwargs: object) -> None: ...

class PolicyFeedback:
    stamp: Time
    base_height_quaternion: list[float]
    heading_linear_velocity: list[float]
    base_angular_velocity: list[float]
    joint_positions: list[float]
    joint_velocities: list[float]
    normalized_air_time: list[float]
    previous_contact: list[bool]
    has_stance: list[bool]
    motion_travel: list[float]
    motion_progress: float
    def __init__(self, **kwargs: object) -> None: ...

class PolicyMetrics:
    stamp: Time
    device: str
    window_seconds: float
    control_interval_ms: float
    published_hz: float
    sample_count: int
    inference_p50_ms: float
    inference_p95_ms: float
    inference_p99_ms: float
    round_trip_p50_ms: float
    round_trip_p95_ms: float
    round_trip_p99_ms: float
    feedback_age_p50_ms: float
    feedback_age_p95_ms: float
    feedback_age_p99_ms: float
    missed_timer_intervals: int
    busy_ticks: int
    discarded_results: int
    adapter_cpu_percent_one_core: float
    adapter_peak_rss_kib: int
    worker_cpu_percent_one_core: float
    worker_peak_rss_kib: float
    def __init__(self, **kwargs: object) -> None: ...

class PolicyAction:
    stamp: Time
    session: str
    sequence: int
    command: ActuatorPositionCommand
    startup_hold: bool
    def __init__(self, **kwargs: object) -> None: ...

class PolicyActionAck:
    session: str
    sequence: int
    forwarded: bool
    def __init__(self, **kwargs: object) -> None: ...

class OrinHeartbeat:
    stamp: Time
    session: str
    sequence: int
    action_sequence: int
    probe_id: int
    policy_ready: bool
    policy_verified: bool
    bundle_id: str
    load_error: str
    preflight_passed: bool
    preflight_reason: str
    policy_active: bool
    policy_present: bool
    degraded: bool
    reason: str
    def __init__(self, **kwargs: object) -> None: ...

class ClockProbe:
    id: int
    stamp: Time
    def __init__(self, **kwargs: object) -> None: ...

class ClockReply:
    id: int
    origin_stamp: Time
    received_stamp: Time
    reply_stamp: Time
    def __init__(self, **kwargs: object) -> None: ...

class PolicyReady:
    stamp: Time
    session: str
    bundle_id: str
    verified: bool
    ready: bool
    detail: str
    def __init__(self, **kwargs: object) -> None: ...

class OrinTelemetry:
    stamp: Time
    cpu_percent: float
    gpu_percent: float
    temperature_c: float
    memory_used_bytes: int
    memory_total_bytes: int
    disk_free_bytes: int
    disk_total_bytes: int
    resources_valid: bool
    gpu_available: bool
    run_id: str
    git_commit: str
    scenario: str
    bundle_id: str
    detail: str
    def __init__(self, **kwargs: object) -> None: ...

class GroundTrackerStatus:
    stamp: Time
    enabled: bool
    state: str
    confidence_percent: float
    correction_cm: float
    error: str
    detail: str
    using_previous_correction: bool
    operator_cmd_overridden: bool
    source_age_seconds: float
    obstruction_seconds: float
    def __init__(self, **kwargs: object) -> None: ...

class SupervisorOperatorPrompt:
    id: str
    text: str
    def __init__(self, **kwargs: object) -> None: ...

class SupervisorHealth:
    available: bool
    sample_monotonic_seconds: float
    cpu_count: int
    interface: str
    interface_state: str
    temperature_available: bool
    temperature_c: float
    system_cpu_headroom_available: bool
    system_cpu_headroom_percent: float
    foundation_cpu_available: bool
    foundation_cpu_percent_one_core: float
    policy_only_baseline_percent_one_core: float
    baseline_source: str
    foundation_pid: int
    errors: list[str]
    def __init__(self, **kwargs: object) -> None: ...

class SupervisorStatus:
    stamp: Time
    mode: str
    reason: str
    stop_behavior: str
    script: str
    script_step: int
    script_error: str
    operator_prompt: SupervisorOperatorPrompt
    available_scripts: list[str]
    session: str
    action_sequence: int
    heartbeat_sequence: int
    orin_action_sequence: int
    orin_policy_active: bool
    orin_preflight_passed: bool
    orin_policy_ready: bool
    orin_policy_verified: bool
    orin_bundle_id: str
    rtt_available: bool
    rtt_ms: float
    jitter_ms: float
    health: SupervisorHealth
    missing_controller_heartbeat_axes: list[int]
    hardware_ready: bool
    hardware_readiness_reason: str
    policy_startup_error: str
    actuator_positions: list[ActuatorKinematicState]
    def __init__(self, **kwargs: object) -> None: ...
