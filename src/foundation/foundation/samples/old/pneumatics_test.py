# Pneumatics Testbed
#
# Throwaway program for setting pneumatics pins
#
#

from time import sleep

from gpiozero import DigitalOutputDevice

test_pin = DigitalOutputDevice(10)  # set pin
test_pin.value = 1
sleep(5)

#####################################
