from typing import Any

# Heterogeneous launch/parameter defaults (str, bool, and float values).
POLICY_DEFAULTS: dict[str, Any]

def inference_python(device: str, requested: str = ...) -> str: ...
