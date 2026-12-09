builtin_interfaces/Time stamp
string mode
string reason
string stop_behavior
string script
uint32 script_step
string script_error
SupervisorOperatorPrompt operator_prompt
string[] available_scripts
string session
uint64 action_sequence
uint64 heartbeat_sequence
uint64 orin_action_sequence
bool orin_policy_active
bool orin_preflight_passed
bool orin_policy_ready
bool orin_policy_verified
string orin_bundle_id
bool rtt_available
float64 rtt_ms
float64 jitter_ms
SupervisorHealth health
uint8[] missing_controller_heartbeat_axes

# Complete Pi hardware readiness, independent of policy process state.
bool hardware_ready
string hardware_readiness_reason
# Compatibility field; rejected enables are returned/logged, never readiness latches.
string policy_startup_error
catbot_interfaces/ActuatorKinematicState[] actuator_positions
