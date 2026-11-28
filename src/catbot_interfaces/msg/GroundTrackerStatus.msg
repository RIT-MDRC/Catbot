# Ground tracker reporting; this does not assert a Pi/MC safety verdict.
builtin_interfaces/Time stamp
bool enabled
# active, starting, resetting, error
string state
# Floor support/fit and verification score, not a calibrated probability.
float32 confidence_percent
# Last applied signed correction. NaN when unavailable.
float32 correction_cm
string error
string detail
bool using_previous_correction
bool operator_cmd_overridden
# NaN before the first source status is received.
float32 source_age_seconds
float32 obstruction_seconds
