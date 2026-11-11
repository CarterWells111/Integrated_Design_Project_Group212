from machine import Pin
from utime import sleep

# Digital input test for four sensors at once, used for the line sensors
# (also works for the push button / micro switch).
# Wiring (PicoBot header numbers, see PicoBot - Getting Started p.4):
#   sensor A signal -> header pin 24 (= GP18)
#   sensor B signal -> header pin 25 (= GP19)
#   sensor C signal -> header pin 26 (= GP20)
#   sensor D signal -> header pin 27 (= GP21)
#   all VCC         -> header pin 36 (3V3 OUT), never 5V
#   all GND         -> header pin 23 or 28 (GND)
# The numbers printed on the header are physical pin numbers, not GP numbers.
# GP26/27/28 are kept free because they are the only ADC pins (needed for the Hall sensor).
INPUT_PINS = (18, 19, 20, 21)  # GP18, GP19, GP20, GP21

# Line sensor output (datasheet): white surface -> HIGH (1), black surface -> LOW (0).
# Detecting range is only 1-2 cm, so hold the sensor 1-2 cm above the surface.
# No internal pull-down: on the RP2350 (Pico 2) the internal pull-down can latch an input
# high (RP2350 erratum E9), so the pin keeps reading 1. The line sensor drives its output
# both high and low from a comparator, so no pull resistor is needed.
# Side effect: with a signal wire unplugged that pin floats and may read random values.


def make_inputs():
    "Create one input Pin per GP number in INPUT_PINS"
    return [Pin(n, Pin.IN) for n in INPUT_PINS]  # no pull, see erratum E9 note above


def test_input_poll():
    "Simple poll of all inputs, printed on one line"
    inputs = make_inputs()

    while True:
        # Poll every sensor and print them side by side
        parts = []
        for n, pin in zip(INPUT_PINS, inputs):
            value = pin.value()
            surface = "white" if value else "black"
            parts.append(f"GP{n} = {value} ({surface})")
        print("   ".join(parts))
        sleep(0.2)


def input_irq(p, n):
    "Interrupt handler; n is the GP number of the pin that changed"
    value = p.value()
    print(f"GP{n} changed, value={value}")


def test_input_irq():
    "More advanced, interrupt based input handling"
    inputs = make_inputs()
    for n, pin in zip(INPUT_PINS, inputs):
        # Default arg binds this pin's number to its own handler
        # c.f. https://docs.micropython.org/en/latest/library/machine.Pin.html
        pin.irq(handler=lambda p, n=n: input_irq(p, n))

    while True:
        pass  # irq handling does the rest in this instance


if __name__ == "__main__":
    test_input_poll()
    # test_input_irq()
