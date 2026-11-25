from machine import Pin
from utime import sleep_ms, ticks_ms, ticks_diff

# IR receiver test for the TSOP4838 (Vishay, datasheet in the Moodle data-sheet folder).
# Wiring (M212 interface board, 17 Nov layout; header pin 19 = GP14, see local/board_layout):
#   header pin 19 (= GP14) -> 1 kOhm series resistor R_IR -> J_IR pin S
#   J_IR pin V = 3V3 rail, J_IR pin G = board GND bus; 22 uF electrolytic C_IR across V/G at the connector.
# The TSOP4838 pinout (flat front facing you, pins down) is 1 = OUT, 2 = GND, 3 = VS, which is NOT the
# S, V, G order of the connector: OUT -> S, VS -> V, GND -> G. Never 5V (supply range 2.0-5.5 V, ~0.35 mA).
# Test pin voltage with a meter BEFORE plugging the sensor in (H&S rule from the course slides).
#
# The module output is active low: no IR = 1, IR burst = 0. IR is sent only with the green light
# (task brief) and arrives as a pulsed signal, so the raw pin flickers while the light is green.
# This script turns that into one steady state:
#   GREEN = a falling edge was seen within the last HOLD_MS, RED = none.
# Edges are caught by an interrupt, so there is no sampling loop to tune. Only HOLD_MS needs a value:
# it must be longer than the longest gap inside the traffic light's signal. Check it by watching the
# state while the light is green: it must stay GREEN without dropping out.
# Unknown until measured: the code of the course traffic light. If it never reads GREEN with the light
# on, confirm the carrier frequency with the demonstrator (the module only passes about 38 kHz).
IR_PIN = 14  # GP14 = header pin 19 on the interface board
# Bench 24 Nov: green light = IR present ~160 ms (min 158, max 178), then ~840 ms none (max 842), period ~1 s.
HOLD_MS = 1200  # GREEN stays latched this long after the last burst: above the 1 s period
# Cost: after the light turns red, the state drops to RED up to HOLD_MS later; GREEN is seen within ~1 s.

_last_edge = None  # ticks_ms of the last falling edge, None = never seen


def _on_edge(pin):
    global _last_edge
    _last_edge = ticks_ms()


def start():
    "Attach the edge interrupt; call once"
    global _last_edge
    _last_edge = None
    Pin(IR_PIN, Pin.IN).irq(trigger=Pin.IRQ_FALLING, handler=_on_edge)


def is_green():
    "True while the green-light IR is present (steady, no flicker)"
    t = _last_edge
    return t is not None and ticks_diff(ticks_ms(), t) < HOLD_MS


def test_ir_state():
    "Print RED / GREEN only when the state changes"
    start()
    print("Aim at the traffic light or a TV remote; Ctrl+C or Stop to exit")
    state = None
    while True:
        g = is_green()
        if g != state:
            state = g
            print("GREEN (IR)" if g else "RED (no IR)")
        sleep_ms(10)


_log = [0] * 400  # preallocated: an irq handler must not allocate; holds (level << 20 | ms) per segment
_n = 0
_t_prev = 0
_pin = None


def _on_any_edge(pin):
    global _n, _t_prev
    now = ticks_ms()
    if _n < len(_log):
        # the level that just ended is the opposite of the new pin level
        ended = 1 - pin.value()
        _log[_n] = (ended << 20) | min(ticks_diff(now, _t_prev), 0xFFFFF)
        _n += 1
    _t_prev = now


def test_ir_segments(seconds=10):
    "Hold the green light on the sensor: prints how long the output stays 0 (IR) and 1 (no IR) each time"
    global _n, _t_prev, _pin
    _n = 0
    _t_prev = ticks_ms()
    _pin = Pin(IR_PIN, Pin.IN)
    print(f"Pin starts at {_pin.value()}. Logging {seconds} s with the green light on ...")
    _pin.irq(trigger=Pin.IRQ_FALLING | Pin.IRQ_RISING, handler=_on_any_edge)
    sleep_ms(seconds * 1000)
    _pin.irq(handler=None)
    segs = [(_log[i] >> 20, _log[i] & 0xFFFFF) for i in range(_n)]
    print(f"segments={len(segs)}  (level:ms, 0 = IR present, 1 = no IR)")
    print(" ".join(f"{lvl}:{ms}" for lvl, ms in segs[:60]))
    lows = [ms for lvl, ms in segs if lvl == 0]
    highs = [ms for lvl, ms in segs if lvl == 1]
    if lows:
        print(f"IR present (0) ms: min={min(lows)} max={max(lows)}")
    if highs:
        print(f"no IR (1) ms:      min={min(highs)} max={max(highs)}")


def test_ir_wait_green(timeout_ms=60_000):
    "Mission-style wait: block until the state is GREEN, report how long it took"
    start()
    print("Waiting for the green-light IR ...")
    t0 = ticks_ms()
    while ticks_diff(ticks_ms(), t0) < timeout_ms:
        if is_green():
            print(f"GREEN after {ticks_diff(ticks_ms(), t0)} ms")
            return True
        sleep_ms(10)
    print("timeout, no IR")
    return False


if __name__ == "__main__":
    # test_ir_segments()
    test_ir_state()
    # test_ir_wait_green()
