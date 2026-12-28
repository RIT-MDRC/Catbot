"""Load real Foundation callbacks with only ROS imports replaced."""

import importlib.util
import sys
from types import ModuleType, SimpleNamespace

from tests.paths import FOUNDATION_ROOT_DIR


def load_body_module(monkeypatch):
    monkeypatch.syspath_prepend(str(FOUNDATION_ROOT_DIR))
    modules = {
        "std_msgs.msg": {"String": SimpleNamespace},
        "rclpy": {},
        "rcl_interfaces.msg": {
            "ParameterDescriptor": SimpleNamespace,
            "SetParametersResult": SimpleNamespace,
        },
        "rclpy.node": {"Node": object},
        "rclpy.parameter": {
            "Parameter": lambda name, value=None: SimpleNamespace(
                name=name, value=value
            )
        },
        "rclpy.executors": {
            "ExternalShutdownException": type(
                "ExternalShutdownException", (Exception,), {}
            )
        },
        "rclpy.signals": {"SignalHandlerOptions": SimpleNamespace(NO=0)},
        "rclpy.qos": dict.fromkeys(
            ("DurabilityPolicy", "HistoryPolicy", "QoSProfile", "ReliabilityPolicy"),
            object,
        ),
        "catbot_interfaces.msg": dict.fromkeys(
            (
                "ActuatorErrorState",
                "ActuatorKinematicState",
                "ActuatorPositionCommand",
                "BodyErrorState",
                "BodyKinematicState",
            ),
            object,
        ),
        "catbot_interfaces.srv": {"MotorCommand": object, "RebootControllers": object},
    }
    for name, attrs in modules.items():
        module = ModuleType(name)
        module.__dict__.update(attrs)
        monkeypatch.setitem(sys.modules, name, module)
    spec = importlib.util.spec_from_file_location(
        "body_io_under_test", FOUNDATION_ROOT_DIR / "main.py"
    )
    assert spec is not None
    assert spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module
