from typing import Annotated

from component.adc.adc import ADCAnalogInputDevice
from state_management import Identifier, create_masked_context, device_action
from state_management.generic_devices.generic_devices import analog_input_device_ctx

ctx = create_masked_context(analog_input_device_ctx, "analog_pin")

AnalogPin = Annotated[ADCAnalogInputDevice | str, Identifier(ctx)]


@device_action(ctx)
def read_data(pin: ADCAnalogInputDevice) -> float:
    return pin.value
