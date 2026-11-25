from machine import Pin
from utime import sleep_ms, ticks_ms, ticks_diff

# Push button test for the bare 2-terminal panel-mount push button (no LED, no module board).
# Wiring (interface board, 17 Nov layout; PicoBot header numbers, see PicoBot - Getting Started p.4):
#   header pin 29 (= GP22) -> 1 kOhm series resistor R_BTN -> J_BTN pin S -> button lug 1
#   J_BTN pin G (board GND bus)                                -> button lug 2
#   J_BTN pin V is not fitted (the button has only S and G); no debounce capacitor on the board.
# The lugs are interchangeable. Check first with a multimeter (continuity mode) that the
# button is normally open: no beep when released, beep while pressed.
#
# The internal pull-up holds the pin at 3V3, so released -> 1, pressed -> 0 (active-low).
# Pull-up, not pull-down: RP2350 erratum E9 only affects the internal pull-down.
# Current when pressed is about 3.3 V / ~51 kOhm (internal pull-up + 1 kOhm series), i.e. tens of uA;
# the pin sits at about 0.07 V when pressed, still a clean logic 0.
# Debounce is in software only (DEBOUNCE_MS below), since the board has no debounce capacitor.
BUTTON_PIN = 22  # GP22 (GP20 is now the front-left line sensor, see slow_line_drive.py)

DEBOUNCE_MS = 30  # a new level must stay stable this long before it counts


def test_button_raw():
    "Print the raw pin value; use this first to check the wiring (held-down must read 0 through the 1 kOhm)"
    button = Pin(BUTTON_PIN, Pin.IN, Pin.PULL_UP)
    while True:
        value = button.value()
        print(f"GP{BUTTON_PIN} = {value} ({'released' if value else 'PRESSED'})")
        sleep_ms(200)


def test_button_count():
    "Count presses with and without debounce; the two counts differ if the button bounces"
    button = Pin(BUTTON_PIN, Pin.IN, Pin.PULL_UP)
    raw_last = button.value()
    stable = raw_last
    changed_at = ticks_ms()
    raw_presses = 0
    presses = 0
    print("Press the button N times; Ctrl+C or Stop to exit")

    while True:
        raw = button.value()
        if raw != raw_last:
            # Every raw 1 -> 0 edge, including bounces
            if raw == 0:
                raw_presses += 1
            raw_last = raw
            changed_at = ticks_ms()
        elif raw != stable and ticks_diff(ticks_ms(), changed_at) >= DEBOUNCE_MS:
            # Level has been stable for DEBOUNCE_MS: accept it
            stable = raw
            if stable == 0:
                presses += 1
                print(f"press {presses}  (raw edges so far: {raw_presses})")
        sleep_ms(1)


if __name__ == "__main__":
    # test_button_raw()
    test_button_count()
