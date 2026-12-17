from types import SimpleNamespace
from unittest.mock import Mock

from catbot_supervisor.script_errors import ERROR_FIELDS, clear_timeout_reason
from catbot_supervisor_pi.scripts import ScriptRunner
from catbot_supervisor_pi.step import MotorStep, WaitClearStep


def state(**updates):
    return SimpleNamespace(
        **{**dict.fromkeys(ERROR_FIELDS, 0), "heartbeat_available": True, **updates}
    )


def test_timeout_reports_only_blocking_axes_and_their_decoded_faults():
    body = {
        "bra": state(
            axis_error_flags=256,
            axis_error_messages=["ENCODER_FAILED"],
            encoder_error_flags=128,
            encoder_error_messages=["ABS_SPI_COM_FAIL"],
        ),
        "bla": state(),
        "frk": state(heartbeat_available=False),
    }
    motor_command = Mock()
    context = SimpleNamespace(
        actuator_names=tuple(body),
        body_fresh=lambda now: True,
        body_axes=lambda: body,
        motor_command=motor_command,
    )
    runner = ScriptRunner(context)
    runner.start(
        [
            WaitClearStep(names=tuple(body), timeout=3),
            MotorStep("state", state=3),
        ]
    )
    runner.tick(0)
    runner.tick(3)
    assert "wait_clear (3 s)" in runner.error
    assert (
        "bra: axis=256 [ENCODER_FAILED], encoder=128 [ABS_SPI_COM_FAIL]" in runner.error
    )
    assert "frk: no fresh CAN heartbeat" in runner.error
    assert "bla:" not in runner.error
    assert not runner.active
    motor_command.assert_not_called()


def test_missing_stale_and_already_cleared_feedback_have_distinct_messages():
    assert "No fresh /body/state/error" in clear_timeout_reason({}, ("a",), 3, False)
    assert "a: missing motor status" in clear_timeout_reason({}, ("a",), 3, True)
    assert "latest report has no blocking axis faults" in clear_timeout_reason(
        {"a": state()}, ("a",), 3, True
    )


def test_undecoded_flags_keep_numeric_value_and_selection_is_respected():
    body = {"a": state(axis_error_flags=256), "b": state(axis_error_flags=8192)}
    message = clear_timeout_reason(body, ("a",), 3, True)
    assert "axis=256 [UNDECODED]" in message
    assert "b:" not in message
