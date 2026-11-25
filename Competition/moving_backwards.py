"""Button-controlled reverse-steering trials beside first_competition.py.

Place the vehicle on a line with space behind it. Press and release GP22
to start. Press GP22 again to stop early.
"""

try:
    from . import first_competition as core
except ImportError:
    import first_competition as core


TRIAL_MS = 1000


def run_trial(pins, drive, button, clock):
    changes = []
    previous = None
    started = clock.now_ms()
    try:
        while True:
            elapsed = clock.diff_ms(clock.now_ms(), started)
            if not button.value():
                return "Stopped by GP22", changes
            if elapsed >= TRIAL_MS:
                return "Trial time elapsed", changes
            front = core.read_drive_pattern(pins, drive)[:2]
            drive.write(-core.REVERSE_DUTY, -core.REVERSE_DUTY)
            if front != previous:
                changes.append((elapsed, front, drive.wheel_duties))
                previous = front
            clock.sleep_ms(core.POLL_MS)
    finally:
        drive.stop()


def wait_stable(button, clock, level):
    since = clock.now_ms()
    while True:
        now = clock.now_ms()
        if button.value() != level:
            since = now
        elif clock.diff_ms(now, since) >= 40:
            return
        clock.sleep_ms(core.POLL_MS)


def main():
    from machine import Pin, PWM

    button = Pin(22, Pin.IN, Pin.PULL_UP)
    pins = tuple(Pin(gpio, Pin.IN) for gpio in core.SENSOR_GPIOS)
    left_dir, left_pwm, _ = core.DRIVE_MOTORS[0]
    drive = core.build_drive(Pin, PWM, motor_config=(
        (left_dir, left_pwm, core.POWERED_LEFT_FORWARD_SIGN), core.DRIVE_MOTORS[1]))
    clock = core.SystemClock()
    while True:
        print("GP22 standby: press and release to reverse for %d ms" % TRIAL_MS)
        wait_stable(button, clock, 1)
        wait_stable(button, clock, 0)
        wait_stable(button, clock, 1)
        reason, changes = run_trial(pins, drive, button, clock)
        print(reason)
        for elapsed, front, duties in changes:
            print("%4d ms  FL/FR=%d%d  left/right=%.2f/%.2f" %
                  (elapsed, front[0], front[1], duties[0], duties[1]))


if __name__ == "__main__":
    main()
