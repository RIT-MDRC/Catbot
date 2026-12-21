from dataclasses import dataclass
from typing import TypedDict

from state_management import (
    create_context,
    device,
    device_action,
    device_parser,
)

from . import raw_motor_actions


@device
@dataclass
class Motor:
    raw_motor: raw_motor_actions.RawMotorDevice


ctx = create_context("motor", (Motor,))


class _MotorConfig(TypedDict, total=False):
    raw_motor: raw_motor_actions.RawMotorDevice


@device_parser(ctx)
def parse_motor(config: _MotorConfig) -> Motor:
    return Motor(**config)


@device_action(ctx)
def step_n(motor: Motor, n: int) -> None:
    raw_motor_actions.step_n(motor.raw_motor, n)
