from machine import Pin
from utime import sleep

# Digital input test, used for the line sensor (also works for the push button / micro switch).
# Wiring (PicoBot header numbers, see PicoBot - Getting Started p.4):
#   sensor pin 1 (signal) -> header pin 24 (= GP18)
#   sensor pin 2 (VCC)    -> header pin 36 (3V3 OUT), never 5V
#   sensor pin 3 (GND)    -> header pin 23 (GND, next to pin 24)
# The numbers printed on the header are physical pin numbers, not GP numbers.
# GP26/27/28 are kept free because they are the only ADC pins (needed for the Hall sensor).
INPUT_PIN = 18  # GP18

# Line sensor output (datasheet): white surface -> HIGH (1), black surface -> LOW (0).
# Detecting range is only 1-2 cm, so hold the sensor 1-2 cm above the surface.
# No internal pull-down: on the RP2350 (Pico 2) the internal pull-down can latch an input
# high (RP2350 erratum E9), so the pin keeps reading 1. The line sensor drives its output
# both high and low from a comparator, so no pull resistor is needed.
# Side effect: with the signal wire unplugged the pin floats and may read random values.


def test_input_poll():
    "Simple poll of input"
    input = Pin(INPUT_PIN, Pin.IN)  # no pull, see erratum E9 note above

    while True:
        # Poll the value
        value = input.value()
        surface = "white" if value else "black"
        print(f"Input = {value} ({surface})")
        sleep(0.2)


def input_irq(p):
    "Interrupt handler"
    # print(p)
    value = p.value()
    print(f"Input changed, value={value}")


def test_input_irq():
    "More advanced, interrupt based input handling"
    input = Pin(INPUT_PIN, Pin.IN)  # no pull, see erratum E9 note above
    input.irq(handler=input_irq) # Register irq, you could also consider rising and falling edges c.f. https://docs.micropython.org/en/latest/library/machine.Pin.html

    while True:
        pass # irq handling does the rest in this instance


if __name__ == "__main__":
    test_input_poll()
    # test_input_irq()