from machine import ADC, Pin, PWM
from time import ticks_ms, ticks_diff, sleep_ms

hall = ADC(Pin(26))             # Hall output: GP26
servo = PWM(Pin(15), freq=50)   # Servo signal: GP15

ADC_REF_V = 3.2                 # Set to the measured Pico ADC reference
THRESHOLD_V = 0.10              # Trigger on a change of ±0.10 V
threshold = int(THRESHOLD_V / ADC_REF_V * 65535)
release_threshold = threshold // 2

def set_servo(angle):
    pulse_us = 500 + angle * 2000 // 180
    servo.duty_ns(pulse_us * 1000)

set_servo(135)
sleep_ms(100)                   # Keep magnet away during startup
baseline = sum(hall.read_u16() for _ in range(8)) // 8

direction = 1                   # 1 = default, 2 = increase, 0 = decrease
armed = True
hold_started = None
last_print = ticks_ms()

while True:
    now = ticks_ms()
    reading = hall.read_u16()
    change = reading - baseline

    if hold_started is not None:
        if ticks_diff(now, hold_started) >= 5_000:
            set_servo(135)
            direction = 1
            hold_started = None

    elif not armed:
        # Allow another detection once the magnet has moved away.
        if abs(change) < release_threshold:
            armed = True

    elif abs(change) >= threshold:
        direction = 2 if change > 0 else 0
        set_servo(160)
        hold_started = now
        armed = False

    if ticks_diff(now, last_print) >= 200:
        voltage = reading * ADC_REF_V / 65535
        change_v = change * ADC_REF_V / 65535
        print("Hall: {:.3f} V, change: {:+.3f} V, direction: {}"
              .format(voltage, change_v, direction))
        last_print = now

    sleep_ms(2)