from collections.abc import Callable
from typing import Annotated

from gpiozero import DigitalInputDevice
from state_management import Identifier, create_masked_context, device_action
from state_management.generic_devices.generic_devices import input_device_ctx

ctx = create_masked_context(input_device_ctx, "expander_interrupt")

InterruptPin = Annotated[DigitalInputDevice | str, Identifier(ctx)]


@device_action(ctx)
def on_expander_activated(
    device: DigitalInputDevice, action: Callable[[], None]
) -> bool:
    device.when_activated = action
    return True


@device_action(ctx)
def on_expander_deactivated(
    device: DigitalInputDevice, action: Callable[[], None]
) -> bool:
    device.when_deactivated = action
    return True
