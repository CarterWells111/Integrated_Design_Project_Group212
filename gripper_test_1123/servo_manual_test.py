"""Standalone, servo-only angle check for the DSS-M15S on a Pico.

Servo 1 uses GP15; Servo 2 uses GP13. Run this file, or call run(13).
The three-wire servo has no position feedback. Reported angles are commands.
Test unloaded first. The 0..270 degree bench range is not a calibrated gripper
range. No open or closed position is assumed, and no automatic sweep runs.
"""

SIGNAL_GPIO = 15
PWM_FREQ = 50
MIN_PULSE_US = 500
MAX_PULSE_US = 2500
SPAN_DEG = 270
RAMP_STEP_DEG = 2
RAMP_STEP_MS = 20

HELP = """Servo-only manual test. The wheels are not controlled.
Start unloaded; identify a small usable range before fitting the mechanism.
The first angle after startup or off moves directly because position is unknown.
Commands:
  a <degrees>     move to an angle within the session limits
  u <us>          move using a 500..2500 microsecond pulse
  lim <lo> <hi>   narrow the session limits (degrees); does not move
  r              show the last commanded angle, not a measured position
  off            stop PWM; the servo no longer actively holds its position
  q              stop PWM and quit
  help           print these commands
Ctrl+C also stops PWM and quits. No opening or closing angles are preselected."""


def _number(value, name):
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or value != value or value in (float("inf"), -float("inf"))):
        raise ValueError(name + " must be a finite number")
    return float(value)


class ManualServo:
    """A PWM output with explicit moves and no inferred grip feedback."""

    def __init__(self, pwm, sleep_ms, output=print):
        self.pwm = pwm
        self.sleep_ms = sleep_ms
        self.output = output
        self.lo = 0.0
        self.hi = float(SPAN_DEG)
        self.angle = None
        self.pwm.freq(PWM_FREQ)
        self.pwm.duty_u16(0)

    def _write(self, angle):
        pulse = MIN_PULSE_US + angle * (MAX_PULSE_US - MIN_PULSE_US) / SPAN_DEG
        duty = int(pulse * PWM_FREQ * 65535 / 1000000)
        self.pwm.duty_u16(duty)
        self.angle = angle

    def move_to(self, angle):
        angle = _number(angle, "angle")
        if not self.lo <= angle <= self.hi:
            raise ValueError("angle must be within {:.1f}..{:.1f} degrees".format(self.lo, self.hi))
        if self.angle is None:
            self.output("Position unknown: moving directly to {:.1f} degrees; test unloaded.".format(angle))
            self._write(angle)
            return
        while self.angle != angle:
            step = min(float(RAMP_STEP_DEG), abs(angle - self.angle))
            target = self.angle + step if angle > self.angle else self.angle - step
            self._write(target)
            self.sleep_ms(RAMP_STEP_MS)

    def move_pulse(self, pulse_us):
        pulse_us = _number(pulse_us, "pulse")
        if not MIN_PULSE_US <= pulse_us <= MAX_PULSE_US:
            raise ValueError("pulse must be within 500..2500 microseconds")
        self.move_to((pulse_us - MIN_PULSE_US) * SPAN_DEG / (MAX_PULSE_US - MIN_PULSE_US))

    def set_limits(self, lo, hi):
        lo, hi = _number(lo, "lower limit"), _number(hi, "upper limit")
        if not 0 <= lo < hi <= SPAN_DEG:
            raise ValueError("limits must satisfy 0 <= lo < hi <= 270")
        if self.angle is not None and not lo <= self.angle <= hi:
            raise ValueError("use off before setting limits that exclude the current command")
        self.lo, self.hi = lo, hi

    def report(self):
        if self.angle is None:
            self.output("PWM off; actual position unknown. No position feedback is fitted.")
        else:
            pulse = MIN_PULSE_US + self.angle * (MAX_PULSE_US - MIN_PULSE_US) / SPAN_DEG
            self.output("Commanded {:.1f} degrees ({:.1f} us); actual position is not measured.".format(
                self.angle, pulse))

    def release(self):
        self.pwm.duty_u16(0)
        self.angle = None

    def deinit(self):
        try:
            self.release()
        finally:
            self.pwm.deinit()


def interactive(servo, input_fn=input, output=print):
    """Run the manual prompt and release the servo on every exit path."""
    try:
        output(HELP)
        servo.report()
        while True:
            words = input_fn("servo> ").strip().split()
            if not words:
                continue
            command, args = words[0].lower(), words[1:]
            try:
                if command == "q" and not args:
                    break
                if command == "a" and len(args) == 1:
                    servo.move_to(float(args[0]))
                elif command == "u" and len(args) == 1:
                    servo.move_pulse(float(args[0]))
                elif command == "lim" and len(args) == 2:
                    servo.set_limits(float(args[0]), float(args[1]))
                    output("Session limits {:.1f}..{:.1f} degrees; no movement commanded.".format(
                        servo.lo, servo.hi))
                elif command == "r" and not args:
                    pass
                elif command == "off" and not args:
                    servo.release()
                elif command in ("help", "?") and not args:
                    output(HELP)
                else:
                    output("Unknown command or wrong arguments. Enter help.")
                    continue
                servo.report()
            except ValueError as exc:
                output("Invalid command: " + str(exc))
    except KeyboardInterrupt:
        output("Interrupted")
    finally:
        servo.deinit()
        output("Servo PWM stopped and deinitialised.")


def run(signal_gpio=SIGNAL_GPIO):
    if type(signal_gpio) is not int or signal_gpio not in (15, 13):
        raise ValueError("select GP15 (Servo 1) or GP13 (Servo 2)")
    from machine import Pin, PWM
    from time import sleep_ms

    pwm = PWM(Pin(signal_gpio))
    try:
        servo = ManualServo(pwm, sleep_ms)
    except BaseException:
        try:
            pwm.duty_u16(0)
        finally:
            pwm.deinit()
        raise
    print("DSS-M15S manual test on GP{}; PWM starts off.".format(signal_gpio))
    interactive(servo)


if __name__ == "__main__":
    run()
