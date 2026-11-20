from machine import Pin, PWM, ADC
from utime import sleep_ms, ticks_ms, ticks_diff

# Bench test for the DSS-M15S 270 deg servo (PicoBot - Getting Started p.19-21), used to
# find the usable range and grip angle before the 23 November Grab Test.
#
# Wiring: the 3-pin plug goes to the Servo 1 connector (GP15) or Servo 2 (GP13). Match the
# connector marking "1: Control, 2: +V, 3: -V": orange on 1, red on 2, brown on 3. The 6V5
# servo rail needs the 12 V external supply switched on.
#
# Feedback: p.19 lists a 4th analogue feedback wire (0-3.3 V), but the supplied servo has
# only the 3-pin plug (bench, 16 November 2026). FEEDBACK_GPIO is therefore None and the
# feedback commands (r, w, cal, g, h) report that no feedback wire is configured. For a
# 4-wire servo: check the wire stays within 0-3.3 V with a meter, connect it through a
# 1 kOhm series resistor to header pin 31 (GP26, ADC0) and call run(feedback_gpio=26).
#
# Servo spec: 500-2500 us pulse over 270 deg, 1500 us centre, 50-330 Hz, stall current
# 1.4 A at 6 V. Never command an angle past an obstacle without feedback: the stall
# heats the servo and loads the 6V5 rail. With feedback, the grip test stops at contact
# and holds a light squeeze.
#
# Copy this file to the Pico root (no libs needed), then in the REPL (Thonny or MicroPico):
#   import test_servo_feedback as t
#   t.run()                    # interactive menu, see HELP below
# Ctrl+C or "q" releases the servo (no pulses) before returning.

SIGNAL_GPIO = 15     # Servo 1 connector; 13 for Servo 2
FEEDBACK_GPIO = None # no feedback wire on the supplied servo; 26 (ADC0) for a 4-wire servo

SAFE_MIN_DEG = 0     # Narrow these once the servo drives a mechanism
SAFE_MAX_DEG = 270

# Feedback fit volts = CAL_FIT[0] + CAL_FIT[1] * angle_deg, from the "cal" command.
# None until measured. Paste the line that "cal" prints here to keep it for later runs.
CAL_FIT = None

PWM_FREQ = 50
PERIOD_US = 1000000 // PWM_FREQ
MIN_US = 500
MAX_US = 2500
SPAN_DEG = 270

RAMP_STEP_DEG = 2    # Move in small steps so the servo never jumps at full speed
RAMP_STEP_MS = 20
SETTLE_MS = 400      # Wait after a move before reading the feedback
CONTACT_DEG = 8      # Commanded minus measured angle that counts as "blocked"
CONTACT_STEPS = 3    # Consecutive blocked readings needed to call it contact
SQUEEZE_DEG = 4      # Hold this far past the contact angle (light grip)
MIN_FEEDBACK_SWING_V = 0.2  # A cal sweep must change the feedback by at least this much

HELP = """Commands:
  a <deg>          ramp to an angle (clamped to the safe range)
  u <us>           ramp to a pulse width in microseconds
  r                read feedback (16-sample mean)
  w [s]            watch feedback every 200 ms for s seconds (default 5)
  cal [lo hi step] sweep and fit feedback against angle (default safe range, 15 deg)
  g <deg>          grip test: close towards <deg>, stop at contact, hold a light squeeze
  h [s]            hold check after g: same as w, read the err column (default 5 s)
  lim <lo> <hi>    change the safe range for this session
  off              stop the pulses (servo goes limp)
  q                release and quit"""


def angle_to_us(angle):
    return MIN_US + angle * (MAX_US - MIN_US) / SPAN_DEG


def us_to_angle(us):
    return (us - MIN_US) * SPAN_DEG / (MAX_US - MIN_US)


def us_to_u16(us):
    return int(us * 65535 / PERIOD_US)


def fit_line(xs, ys):
    "Least-squares y = a + b*x; returns (a, b, max abs residual)"
    n = len(xs)
    mx = sum(xs) / n
    my = sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    b = sxy / sxx
    a = my - b * mx
    worst = max(abs(y - (a + b * x)) for x, y in zip(xs, ys))
    return a, b, worst


class BenchServo:
    def __init__(self, signal_gpio=SIGNAL_GPIO, feedback_gpio=FEEDBACK_GPIO):
        self.pwm = PWM(Pin(signal_gpio))
        self.pwm.freq(PWM_FREQ)
        self.pwm.duty_u16(0)          # no pulses until the first command
        self.adc = ADC(Pin(feedback_gpio)) if feedback_gpio is not None else None
        self.lo = float(SAFE_MIN_DEG)
        self.hi = float(SAFE_MAX_DEG)
        self.fit = CAL_FIT
        self.angle = None             # last commanded angle; None = unknown / released

    # ---- feedback ----
    def read_volts(self, samples=16):
        if self.adc is None:
            return None
        total = 0
        for _ in range(samples):
            total += self.adc.read_u16()
            sleep_ms(1)
        return total / samples * 3.3 / 65535

    def measured_angle(self, volts=None):
        "Angle from the feedback fit, or None without a fit or feedback wire"
        if volts is None:
            volts = self.read_volts()
        if volts is None or self.fit is None:
            return None
        return (volts - self.fit[0]) / self.fit[1]

    # ---- output ----
    def clamp(self, angle):
        return max(self.lo, min(self.hi, angle))

    def write(self, angle):
        self.angle = angle
        self.pwm.duty_u16(us_to_u16(angle_to_us(angle)))

    def start_angle(self):
        "Where a ramp starts: last command, else the measured position, else None"
        if self.angle is not None:
            return self.angle
        measured = self.measured_angle()
        if measured is not None:
            return self.clamp(measured)
        return None

    def ramp(self, target, on_step=None):
        """Move to target in RAMP_STEP_DEG steps. on_step(cmd) may return False to stop
        early. Returns the last commanded angle."""
        target = self.clamp(target)
        start = self.start_angle()
        if start is None:
            # Position unknown (no fit yet, servo released): one direct move.
            print("  position unknown: moving directly to {:.1f} deg".format(target))
            self.write(target)
            return target
        step = RAMP_STEP_DEG if target >= start else -RAMP_STEP_DEG
        cmd = start
        self.write(cmd)               # starts the pulses if the servo was released
        while (target - cmd) * step > 0:
            cmd = cmd + step
            if (target - cmd) * step < 0:
                cmd = target
            self.write(cmd)
            sleep_ms(RAMP_STEP_MS)
            if on_step is not None and on_step(cmd) is False:
                break
        return self.angle

    def release(self):
        self.pwm.duty_u16(0)
        self.angle = None

    def deinit(self):
        self.release()
        self.pwm.deinit()


# ---- tests ----

def report(servo, label=""):
    volts = servo.read_volts()
    cmd = servo.angle
    if cmd is None:
        parts = ["cmd released"]
    else:
        parts = ["cmd {:.1f} deg ({:.0f} us)".format(cmd, angle_to_us(cmd))]
    if volts is None:
        parts.append("no feedback wire")
    else:
        parts.append("fb {:.3f} V".format(volts))
        meas = servo.measured_angle(volts)
        if meas is not None:
            parts.append("meas {:.1f} deg".format(meas))
            if cmd is not None:
                parts.append("err {:+.1f}".format(cmd - meas))
    print("  " + (label + " " if label else "") + ", ".join(parts))


def watch(servo, seconds=5.0):
    t0 = ticks_ms()
    while ticks_diff(ticks_ms(), t0) < seconds * 1000:
        report(servo, "{:5.1f} s".format(ticks_diff(ticks_ms(), t0) / 1000))
        sleep_ms(200)


def calibrate(servo, lo=None, hi=None, step=15.0):
    "Step through the range, record feedback volts at each angle and fit a line"
    if servo.adc is None:
        print("  no feedback wire configured")
        return
    lo = servo.lo if lo is None else max(servo.lo, lo)
    hi = servo.hi if hi is None else min(servo.hi, hi)
    angles = []
    a = lo
    while a < hi:
        angles.append(a)
        a += step
    angles.append(hi)
    print("  cmd_deg  pulse_us  fb_V")
    xs, ys = [], []
    for angle in angles:
        servo.ramp(angle)
        sleep_ms(SETTLE_MS)
        volts = servo.read_volts(32)
        xs.append(angle)
        ys.append(volts)
        print("  {:7.1f}  {:8.0f}  {:.3f}".format(angle, angle_to_us(angle), volts))
    if len(xs) < 2:
        print("  need at least two points")
        return
    a, b, worst = fit_line(xs, ys)
    if abs(b) * (max(xs) - min(xs)) < MIN_FEEDBACK_SWING_V:
        print("  feedback barely changes ({:.3f} V over the sweep): check the wire; fit not kept".format(
            abs(b) * (max(xs) - min(xs))))
        return
    servo.fit = (a, b)
    print("  fit: volts = {:.4f} + {:.5f} * deg, worst residual {:.3f} V ({:.1f} deg)".format(
        a, b, worst, worst / abs(b) if b else 0))
    print("  keep it: CAL_FIT = ({:.4f}, {:.5f})".format(a, b))


def grip(servo, target):
    """Close towards target. Contact = measured angle lags the command by more than
    CONTACT_DEG for CONTACT_STEPS readings in a row. Then hold SQUEEZE_DEG past contact."""
    if servo.fit is None:
        print("  run cal first: the grip test needs the feedback fit")
        return
    start = servo.start_angle()
    direction = 1 if servo.clamp(target) >= start else -1
    state = {"count": 0, "contact": None}

    def check(cmd):
        meas = servo.measured_angle(servo.read_volts(4))
        lag = (cmd - meas) * direction
        if lag > CONTACT_DEG:
            state["count"] += 1
            if state["count"] >= CONTACT_STEPS:
                state["contact"] = meas
                return False
        else:
            state["count"] = 0
        return True

    t0 = ticks_ms()
    servo.ramp(target, on_step=check)
    elapsed = ticks_diff(ticks_ms(), t0)
    if state["contact"] is None:
        sleep_ms(SETTLE_MS)
        report(servo, "no contact after {} ms:".format(elapsed))
        return
    hold = servo.clamp(state["contact"] + direction * SQUEEZE_DEG)
    servo.write(hold)
    sleep_ms(SETTLE_MS)
    print("  contact at {:.1f} deg after {} ms; holding {:.1f} deg".format(state["contact"], elapsed, hold))
    report(servo, "holding:")


def run(signal_gpio=SIGNAL_GPIO, feedback_gpio=FEEDBACK_GPIO):
    servo = BenchServo(signal_gpio, feedback_gpio)
    print("DSS-M15S test: signal GP{}, feedback {}".format(
        signal_gpio, "GP{}".format(feedback_gpio) if feedback_gpio is not None else "none"))
    print("Safe range {}-{} deg, fit {}".format(servo.lo, servo.hi, servo.fit))
    print(HELP)
    report(servo, "start:")
    try:
        while True:
            words = input("servo> ").strip().split()
            if not words:
                continue
            cmd, args = words[0].lower(), words[1:]
            try:
                nums = [float(x) for x in args]
            except ValueError:
                print("  numbers expected")
                continue
            if cmd == "q":
                break
            elif cmd == "a" and len(nums) == 1:
                servo.ramp(nums[0])
                sleep_ms(SETTLE_MS)
                report(servo)
            elif cmd == "u" and len(nums) == 1:
                servo.ramp(us_to_angle(max(MIN_US, min(MAX_US, nums[0]))))
                sleep_ms(SETTLE_MS)
                report(servo)
            elif cmd == "r":
                report(servo)
            elif cmd in ("w", "h"):
                if servo.adc is None:
                    print("  no feedback wire configured")
                else:
                    watch(servo, nums[0] if nums else 5.0)
            elif cmd == "cal" and len(nums) in (0, 3):
                calibrate(servo, *nums)
            elif cmd == "g" and len(nums) == 1:
                grip(servo, nums[0])
            elif cmd == "lim" and len(nums) == 2 and 0 <= nums[0] < nums[1] <= SPAN_DEG:
                servo.lo, servo.hi = nums
                print("  safe range {}-{} deg".format(servo.lo, servo.hi))
            elif cmd == "off":
                servo.release()
                report(servo)
            else:
                print(HELP)
    except KeyboardInterrupt:
        pass
    finally:
        servo.deinit()
        print("servo released")


if __name__ == "__main__":
    run()
