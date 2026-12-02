"""Generated standalone Competition route. Run explicitly via the Pico REPL.
Source: tools/build_competition_routes.py and current Competition modules.
Edit the source modules, then rebuild; no on-board project imports are needed.
"""

class _BundleNamespace:
    pass

SENSOR_GPIOS = (20, 19, 21, 18)

POWERED_LEFT_FORWARD_SIGN = 1

FORWARD_DUTY_BOOST = 0.01

STRAIGHT_REVERSE_DUTY = 0.61

PHYSICAL_PIVOT_DUTY = 0.60

POWERED_ROUTE_REVISION = "gripper-route-1123-v1"

LOADING_BAY = 3

DROPOFF_BAY = 2

FOLLOW_DUTY = 0.60

RIGHT_FOLLOW_DUTY = 0.60

MAIN_FOLLOW_DUTY = 0.85

MAIN_LINE_STAGES = ("TO_FIRST_CORNER", "COUNT_PICKUP", "COUNT_DROPOFF", "TO_HOME_CORNER",
                    "TO_FINISH")

ONE_SIDE_STEER = 0.12

BAY_ONE_SIDE_STEER = 0.20

BAY_PIVOT_EXTRA_MS = 100

STEER_RAMP = 0.04

STEER_STEP = 0.03

POLL_MS = 10

START_SIDE_IGNORE_MS = 3000

SIDE_CONFIRMATIONS = 5

MARKER_CONFIRMATIONS = 3

LINE_LOST_LIMIT_MS = 5000

RECOVER_INNER_DUTY = 0.25

SIDE_SENSOR_TO_AXLE_CM = 8

FOLLOW_SPEED_CM_PER_S = 20

AXLE_ALIGN_MS = int(1000 * SIDE_SENSOR_TO_AXLE_CM / FOLLOW_SPEED_CM_PER_S)

PIVOT_DUTY = 0.55

PIVOT_STOP_MS = 150

PIVOT_MIN_MS = 300

PIVOT_CONFIRMATIONS = 1

TURN_FRONT_PAIR_CONFIRMATIONS = 2

PIVOT_PAIR_WINDOW_MS = 100

PIVOT_DARK_MS = 100

PIVOT_TIMEOUT_MS = 5000

REVERSE_DUTY = 0.60

REVERSE_TIMEOUT_MS = 4000

DROPOFF_FORWARD_MS = 900

DROPOFF_RELEASE_MS = 300

DROPOFF_EXIT_PAUSE_MS = 0

PICKUP_SPUR_MIN_MS = 800

LOADING_REVERSE_MS = 1600

MAIN_LINE_PAIR_WINDOW_MS = 300

TURN_180_LINE = 3

TURN_180_MERGE_MS = 400

TURN_180_LATE_MS = 3000

TURN_180_TIMEOUT_MS = 8000

def pickup_branches():
    """Left branches up to the loading bay: both dropoff spurs, then the loading bays."""
    return 2 + LOADING_BAY

def dropoff_branches():
    """Right branches from the loading bay back to the dropoff bay."""
    return (LOADING_BAY - 1) + (3 - DROPOFF_BAY)

class _DualSideMarker:
    """Confirm a new both-high marker after stable clearance of the previous one."""

    def __init__(self):
        self.armed = False
        self.clear_samples = 0
        self.high_samples = 0

    def observe(self, both_high):
        if not both_high:
            self.high_samples = 0
            self.clear_samples = min(self.clear_samples + 1, MARKER_CONFIRMATIONS)
            if self.clear_samples == MARKER_CONFIRMATIONS:
                self.armed = True
            return False
        self.clear_samples = 0
        if not self.armed:
            return False
        self.high_samples += 1
        return self.high_samples == MARKER_CONFIRMATIONS

class _Pivot:
    """Drive the axle onto the line, then spin in place to the line_number-th line.

    Each time a front sensor lights after both fronts were dark for PIVOT_DARK_MS is one
    line contact. The pivot ends on contact line_number once both fronts have lit
    within PIVOT_PAIR_WINDOW_MS of each other during it.
    """

    def __init__(self, side, now, axle_ms=AXLE_ALIGN_MS, line_number=1, merge_ms=0,
                 timeout_ms=PIVOT_TIMEOUT_MS, late_ms=None):
        self.side = side
        self.axle_ms = axle_ms
        self.line_number = line_number
        self.merge_ms = merge_ms
        self.timeout_ms = timeout_ms
        self.late_ms = late_ms
        self.contact_at = 0
        self.gap_started = None
        self.label = "PIVOT " + side
        self.started = now
        self.departed = False
        self.dark_since = None
        self.in_contact = False
        self.contacts = 0
        self.samples = 0
        self.left_seen = None
        self.right_seen = None

    def _spin(self, drive):
        duty = -PIVOT_DUTY if self.side == "LEFT" else PIVOT_DUTY
        drive.write(duty, -duty)

    def step(self, drive, clock, now, pattern, output):
        """Drive one tick. Return "DONE", an error message, or None while running."""
        front_left, front_right = pattern[0], pattern[1]
        elapsed = clock.diff_ms(now, self.started)
        if elapsed < self.axle_ms:
            drive.write(FOLLOW_DUTY, RIGHT_FOLLOW_DUTY)
            return None
        elapsed -= self.axle_ms
        if elapsed < PIVOT_STOP_MS:
            drive.stop()
            return None
        if elapsed >= PIVOT_STOP_MS + self.timeout_ms:
            return "Pivot %s timed out without finding the line; stopped" % self.side
        ready = False
        if not (front_left or front_right):
            if self.dark_since is None:
                self.dark_since = now
            if clock.diff_ms(now, self.dark_since) >= PIVOT_DARK_MS:
                # Clear of the line it starts on, or of the last line contact.
                if self.in_contact:
                    self.gap_started = self.dark_since
                self.departed = True
                self.in_contact = False
        else:
            self.dark_since = None
            if self.departed and not self.in_contact:
                self.in_contact = True
                self.left_seen = None
                self.right_seen = None
                gap = (clock.diff_ms(now, self.gap_started)
                       if self.gap_started is not None else None)
                # Contacts inside the noise guard are tracked but not counted.
                if elapsed < PIVOT_STOP_MS + PIVOT_MIN_MS:
                    pass
                elif self.contacts and gap is not None and gap <= self.merge_ms:
                    output("Pivot %s: line contact at %d ms, %d ms gap: same line %d/%d" % (
                        self.side, elapsed, gap, self.contacts, self.line_number))
                else:
                    self.contacts += 1
                    self.contact_at = elapsed
                    output("Pivot %s: line contact %d/%d at %d ms%s" % (
                        self.side, self.contacts, self.line_number, elapsed,
                        "" if gap is None else ", %d ms gap" % gap))
            late = (self.late_ms is not None and self.contacts >= self.line_number - 1
                    and self.contacts >= 1 and self.contact_at >= PIVOT_STOP_MS + self.late_ms)
            if self.in_contact and (self.contacts >= self.line_number or late):
                if front_left:
                    self.left_seen = now
                if front_right:
                    self.right_seen = now
                ready = (self.left_seen is not None and self.right_seen is not None
                         and abs(clock.diff_ms(self.left_seen, self.right_seen))
                         <= PIVOT_PAIR_WINDOW_MS)
        self.samples = self.samples + 1 if ready else 0
        if self.samples >= PIVOT_CONFIRMATIONS:
            return "DONE"
        self._spin(drive)
        return None

class _PivotPlus:
    """Run a pivot, then keep turning the same way for extra_ms past the line."""

    def __init__(self, pivot, extra_ms):
        self.pivot = pivot
        self.extra_ms = extra_ms
        self.label = pivot.label
        self.done_at = None

    def step(self, drive, clock, now, pattern, output):
        if self.done_at is None:
            result = self.pivot.step(drive, clock, now, pattern, output)
            if result != "DONE" or self.extra_ms <= 0:
                return result
            self.done_at = now
            self.label = self.pivot.label + " EXTRA"
        if clock.diff_ms(now, self.done_at) >= self.extra_ms:
            return "DONE"
        if self.pivot.side == "LEFT":
            drive.write(-PIVOT_DUTY, PIVOT_DUTY)
        else:
            drive.write(PIVOT_DUTY, -PIVOT_DUTY)
        return None

class _Turnaround:
    """Back up briefly from the loading bay line end, then pivot left 180 degrees."""

    def __init__(self, now, reverse_ms=LOADING_REVERSE_MS, pause_ms=PIVOT_STOP_MS):
        self.label = "BACK UP"
        self.started = now
        self.reverse_ms = reverse_ms
        self.pause_ms = pause_ms
        self.reverse_started = None
        self.pivot = None

    def step(self, drive, clock, now, pattern, output):
        """Drive one tick. Return "DONE", an error message, or None while running."""
        if self.pivot is not None:
            return self.pivot.step(drive, clock, now, pattern, output)
        elapsed = clock.diff_ms(now, self.started)
        if elapsed < self.pause_ms:
            drive.stop()
            return None
        if self.reverse_started is None:
            self.reverse_started = now
        if clock.diff_ms(now, self.reverse_started) < self.reverse_ms:
            drive.write(-REVERSE_DUTY, -REVERSE_DUTY)
        else:
            drive.stop()
            # The fronts are back on the bay line, so they must leave it before lines
            # are counted: the neighbouring bay line, then the own bay line at 180.
            self.pivot = _Pivot("LEFT", now, axle_ms=0, line_number=TURN_180_LINE,
                                late_ms=TURN_180_LATE_MS,
                                merge_ms=TURN_180_MERGE_MS, timeout_ms=TURN_180_TIMEOUT_MS)
            self.label = "TURN 180"
            output("Loading bay: backed up, turning 180 degrees")
        return None

class _BayExit:
    """Reverse out of a bay spur, square up on the main line, then pivot left onto it."""

    def __init__(self, bay, now, pause_ms=PIVOT_STOP_MS):
        self.bay = bay
        self.pause_ms = pause_ms
        self.label = "REVERSE"
        self.started = now
        self.left_samples = 0
        self.right_samples = 0
        self.left_done = False
        self.right_done = False
        self.pivot = None

    def step(self, drive, clock, now, pattern, output):
        """Drive one tick. Return "DONE", an error message, or None while running."""
        if self.pivot is not None:
            return self.pivot.step(drive, clock, now, pattern, output)
        left, right = pattern[2], pattern[3]
        elapsed = clock.diff_ms(now, self.started)
        if elapsed < self.pause_ms:
            drive.stop()
            return None
        if elapsed >= self.pause_ms + REVERSE_TIMEOUT_MS:
            return "%s bay reverse timed out before both side sensors lit; stopped" % self.bay
        self.left_samples = self.left_samples + 1 if left else 0
        self.right_samples = self.right_samples + 1 if right else 0
        self.left_done = self.left_done or self.left_samples >= MARKER_CONFIRMATIONS
        self.right_done = self.right_done or self.right_samples >= MARKER_CONFIRMATIONS
        if self.left_done and self.right_done:
            drive.write(FOLLOW_DUTY, RIGHT_FOLLOW_DUTY)
            self.pivot = _Pivot("LEFT", now)
            self.label = "PIVOT LEFT"
            output("%s bay: side sensors on main line, pivoting left" % self.bay)
        else:
            drive.write(0 if self.left_done else -REVERSE_DUTY,
                        0 if self.right_done else -REVERSE_DUTY)
        return None

_STAGE_MESSAGES = {
    "COUNT_PICKUP": "First corner pivot done: counting pickup branches",
    "PICKUP_SPUR": "Loading bay pivot done: driving to the line end",
    "PICKUP_EXIT": "Loading bay turn done: driving back to the main line",
    "COUNT_DROPOFF": "Main line pivot done: counting right branches to dropoff",
    "DROPOFF_FORWARD": "Dropoff pivot done: driving forward",
    "TO_HOME_CORNER": "Dropoff exit done: driving to the home corner",
    "TO_FINISH": "Home corner pivot done: driving to start area",
}

GRIPPER_GPIO = 15

GRIPPER_PWM_HZ = 50

GRIPPER_MIN_US = 500

GRIPPER_MAX_US = 2500

GRIPPER_SPAN_DEG = 270

GRIPPER_WAIT_MS = 3000

PICKUP_CLOSE_WAIT_MS = 2000

GRIPPER_OPEN_DEG = 180

GRIPPER_CLOSED_DEG = 195

TILT_GPIO = 13

TILT_DOWN_DEG = 15

TILT_CARRY_DEG = 0

TILT_STEP_MS = 1500

PICKUP_END_FORWARD_MS = 300

def _valid_gripper_angles(open_deg, closed_deg):
    for value in (open_deg, closed_deg):
        if (type(value) not in (int, float) or not 0 <= value <= GRIPPER_SPAN_DEG):
            raise ValueError("Set measured GRIPPER_OPEN_DEG and GRIPPER_CLOSED_DEG in 0..270")
    if open_deg == closed_deg:
        raise ValueError("Open and closed angles must be different")

class ServoGripper:
    """Command a three-wire servo; angle commands are not measured grip evidence."""

    def __init__(self, Pin, PWM, open_deg, closed_deg, gpio=GRIPPER_GPIO, tilt_gpio=None):
        _valid_gripper_angles(open_deg, closed_deg)
        if gpio not in (13, 15) or tilt_gpio not in (None, 13, 15) or tilt_gpio == gpio:
            raise ValueError("Use Servo 1 GP15 and Servo 2 GP13, one servo each")
        self.open_deg = open_deg
        self.closed_deg = closed_deg
        self.pwm = self._servo(Pin, PWM, gpio)
        self.tilt_pwm = None if tilt_gpio is None else self._servo(Pin, PWM, tilt_gpio)
        self.last_command = None
        self.last_tilt = None

    @staticmethod
    def _servo(Pin, PWM, gpio):
        pwm = PWM(Pin(gpio))
        pwm.duty_u16(0)
        pwm.freq(GRIPPER_PWM_HZ)
        return pwm

    @staticmethod
    def _duty(angle):
        pulse_us = GRIPPER_MIN_US + angle * (GRIPPER_MAX_US - GRIPPER_MIN_US) / GRIPPER_SPAN_DEG
        period_us = 1000000 // GRIPPER_PWM_HZ
        return int(pulse_us * 65535 / period_us)

    def _write(self, angle):
        self.pwm.duty_u16(self._duty(angle))
        self.last_command = angle

    def _tilt(self, angle):
        if self.tilt_pwm is not None:
            self.tilt_pwm.duty_u16(self._duty(angle))
            self.last_tilt = angle

    def tilt_down(self):
        self._tilt(TILT_DOWN_DEG)

    def tilt_carry(self):
        self._tilt(TILT_CARRY_DEG)

    def close(self):
        self._write(self.closed_deg)

    def open(self):
        self._write(self.open_deg)

def _tilt(gripper, name):
    """Command the tilt servo if this gripper has one."""
    command = getattr(gripper, name, None)
    if command is not None:
        command()

class _ForwardThen:
    """Drive straight forward for ms, then hand over to the next action."""

    def __init__(self, ms, then, now):
        self.ms = ms
        self.then = then
        self.started = now
        self.label = "FORWARD TO BOX"
        self.handed_over = False

    def step(self, drive, clock, now, pattern, output):
        if not self.handed_over:
            if clock.diff_ms(now, self.started) < self.ms:
                drive.write(FOLLOW_DUTY, RIGHT_FOLLOW_DUTY)
                return None
            self.handed_over = True
            # The gripper wait starts now, after the forward drive.
            self.then.started = now
        self.label = self.then.label
        return self.then.step(drive, clock, now, pattern, output)

class _GripThenMove:
    """Keep wheels stopped for the gripper wait, then start the original manoeuvre."""

    def __init__(self, gripper, command, motion_factory, now):
        self.gripper = gripper
        self.command = command
        self.motion_factory = motion_factory
        self.started = now
        self.commanded = False
        self.second_done = False
        self.motion = None
        self.label = "GRIPPER " + command

    def step(self, drive, clock, now, pattern, output):
        if self.motion is None:
            drive.stop()
            if not self.commanded:
                if self.command == "CLOSE":
                    self.gripper.close()
                    self.started = now
                elif self.command == "OPEN":
                    _tilt(self.gripper, "tilt_down")
                else:
                    raise ValueError("Unknown gripper command")
                self.commanded = True
                output("Gripper %s commanded (%s first): stopped for %d ms (no grip feedback)" %
                       (self.command, "close" if self.command == "CLOSE" else "tilt down",
                        PICKUP_CLOSE_WAIT_MS if self.command == "CLOSE"
                        else TILT_STEP_MS + DROPOFF_RELEASE_MS))
            if (not self.second_done and self.command == "OPEN"
                    and clock.diff_ms(now, self.started) >= TILT_STEP_MS):
                # Dropoff: open after tilting down. (Pickup tilts up after the 180 turn.)
                self.gripper.open()
                self.second_done = True
                output("Gripper OPEN: open commanded")
            # Dropoff reverses DROPOFF_RELEASE_MS after opening; pickup waits the full time.
            wait_ms = (TILT_STEP_MS + DROPOFF_RELEASE_MS if self.command == "OPEN"
                       else PICKUP_CLOSE_WAIT_MS)
            if clock.diff_ms(now, self.started) < wait_ms:
                return None
            # The movement's pause and deadlines start AFTER the gripper wait.
            self.motion = self.motion_factory(now)
            output("Gripper %s wait elapsed: continuing the route" % self.command)
        self.label = self.motion.label
        return self.motion.step(drive, clock, now, pattern, output)

import time

class SystemClock:
    def now_ms(self):
        if hasattr(time, "ticks_ms"):
            return time.ticks_ms()
        return int(time.monotonic() * 1000)

    def diff_ms(self, newer, older):
        if hasattr(time, "ticks_diff"):
            return time.ticks_diff(newer, older)
        return newer - older

    def sleep_ms(self, duration):
        if hasattr(time, "sleep_ms"):
            time.sleep_ms(duration)
        else:
            time.sleep(duration / 1000)

class DirectionPwmMotor:
    """Convert signed commands to PicoBot direction and PWM outputs."""

    def __init__(self, direction, pwm):
        self._direction = direction
        self._pwm = pwm
        self._reverse = None
        self._pwm.duty_u16(0)

    def write(self, command):
        if type(command) not in (int, float) or not -1 <= command <= 1:
            raise ValueError("motor command must be a finite number in -1..1")
        if not command:
            self._pwm.duty_u16(0)
            return
        reverse = int(command < 0)
        if reverse != self._reverse:
            self._pwm.duty_u16(0)
            self._direction.value(reverse)
            self._reverse = reverse
        self._pwm.duty_u16(int(abs(command) * 65535))

def write_reverse_duties(drive, left, right):
    """Pass calibrated reverse duties through adapters; plain drives take them directly."""
    writer = getattr(drive, "write_reverse_duties", drive.write)
    writer(left, right)

class DifferentialDrive:
    """Map normalized wheel commands to explicitly configured motor signs.

    Each motor provider accepts a signed value through write(command). Its
    hardware adapter owns electrical limits, isolation and reversal handling.
    Construction performs no I/O.
    """

    def __init__(self, left, right, left_forward_sign, right_forward_sign):
        for sign in (left_forward_sign, right_forward_sign):
            if type(sign) is not int or sign not in (-1, 1):
                raise ValueError("forward signs must be explicit integers -1 or 1")
        self._left = left
        self._right = right
        self._left_sign = left_forward_sign
        self._right_sign = right_forward_sign
        self.wheel_duties = (0, 0)

    def write(self, left, right):
        for command in (left, right):
            if type(command) not in (int, float) or not -1 <= command <= 1:
                raise ValueError("motor commands must be finite numbers in -1..1")
        if left * right < 0:
            left = PHYSICAL_PIVOT_DUTY if left > 0 else -PHYSICAL_PIVOT_DUTY
            right = -left
        elif left < 0 and right < 0:
            left = right = -STRAIGHT_REVERSE_DUTY
        else:
            if left > 0:
                left = min(1.0, left + FORWARD_DUTY_BOOST)
            if right > 0:
                right = min(1.0, right + FORWARD_DUTY_BOOST)
        self._write_wheels(left, right)

    def write_reverse_duties(self, left, right):
        if not (-1 <= left <= 0 and -1 <= right <= 0):
            raise ValueError("Reverse wheel duties must be between -1 and 0")
        self._write_wheels(left, right)

    def _write_wheels(self, left, right):
        try:
            self._left.write(left * self._left_sign)
            self._right.write(right * self._right_sign)
            self.wheel_duties = (left, right)
        except BaseException:
            # A failed write may already have changed the motor output.
            try:
                self.stop()
            except BaseException:
                pass
            raise

    def stop(self):
        """Attempt zero on both wheels even if the first write fails."""
        try:
            self._left.write(0)
        except BaseException:
            try:
                self._right.write(0)
            except BaseException:
                pass
            raise
        self._right.write(0)
        self.wheel_duties = (0, 0)

DRIVE_MOTORS = ((7, 6, -1), (4, 5, 1))

DRIVE_PWM_HZ = 1000

def read_drive_pattern(pins, drive):
    return tuple(pin.value() for pin in pins)

def build_drive(Pin, PWM, *, motor_config=DRIVE_MOTORS):
    """Create a drive with both PWM outputs at zero."""
    motors = []
    signs = []
    for direction_gpio, pwm_gpio, forward_sign in motor_config:
        direction = Pin(direction_gpio, Pin.OUT, value=0)
        pwm = PWM(Pin(pwm_gpio), freq=DRIVE_PWM_HZ, duty_u16=0)
        motors.append(DirectionPwmMotor(direction, pwm))
        signs.append(forward_sign)
    return DifferentialDrive(motors[0], motors[1], signs[0], signs[1])

def open_gripper_before_route(gripper, drive, clock, output=print):
    """Command open before every start; the servo has no position feedback."""
    drive.stop()
    try:
        gripper.open()
        _tilt(gripper, "tilt_down")
        started = clock.now_ms()
        output("Opening gripper to %s degrees: stopped for %d ms before departure" %
               (GRIPPER_OPEN_DEG, GRIPPER_WAIT_MS))
        while clock.diff_ms(clock.now_ms(), started) < GRIPPER_WAIT_MS:
            drive.stop()
            clock.sleep_ms(POLL_MS)
    finally:
        drive.stop()

BAY_LINK_REVERSE_MS = 2000

BAY_LINK_REVERSE_DUTY = REVERSE_DUTY

BAY_LINK_FORWARD_MIN_MS = 500

BAY_LINK_FORWARD_TIMEOUT_MS = 5000

BAY_LINK_REVERSE_CONFIRM_TIMEOUT_MS = 1000

BAY_LINK_REQUIRE_REVERSE_PAIR = True

BAY_LINK_REQUIRE_DARK_ADVANCE = True

BAY_LINK_REQUIRE_CLEAR_EXIT = True

BAY_LINK_CONFIRMATIONS = MARKER_CONFIRMATIONS

class _BayLinkPivot:
    """Original quarter-turn with exact live front-pair confirmation.

    Side readings are ignored on the first turn. The second turn also requires
    both sides LOW. No axle approach or extra turn is added to this connector.
    """

    def __init__(self, side, now, require_clear_sides=False):
        self.pivot = _Pivot(side, now, axle_ms=0)
        self.require_clear_sides = require_clear_sides
        self.samples = 0
        self.label = "BAY LINK PIVOT " + side

    def step(self, drive, clock, now, pattern, output):
        result = self.pivot.step(drive, clock, now, pattern, output)
        if result != "DONE":
            self.samples = 0
            return result
        eligible = pattern[:2] == (1, 1) and (
            not self.require_clear_sides or pattern[2:] == (0, 0))
        self.samples = self.samples + 1 if eligible else 0
        if self.samples >= TURN_FRONT_PAIR_CONFIRMATIONS:
            return "DONE"
        self.pivot._spin(drive)
        return None

class _BayLink:
    """Reverse, quarter-turn, advance through dark, opposite turn to next spur."""

    def __init__(self, first_side, now, forward_ms=None, reverse_ms=None,
                 require_reverse_pair=None, require_dark_advance=None,
                 require_clear_exit=None):
        if first_side not in ("LEFT", "RIGHT"):
            raise ValueError("A bay link needs a physical LEFT or RIGHT first turn")
        self.forward_ms = BAY_LINK_FORWARD_MIN_MS if forward_ms is None else forward_ms
        self.reverse_ms = BAY_LINK_REVERSE_MS if reverse_ms is None else reverse_ms
        self.require_reverse_pair = (BAY_LINK_REQUIRE_REVERSE_PAIR if require_reverse_pair is None
                                     else require_reverse_pair)
        self.require_dark_advance = (BAY_LINK_REQUIRE_DARK_ADVANCE if require_dark_advance is None
                                     else require_dark_advance)
        self.require_clear_exit = (BAY_LINK_REQUIRE_CLEAR_EXIT if require_clear_exit is None
                                   else require_clear_exit)
        durations = (self.reverse_ms, self.forward_ms,
                     BAY_LINK_FORWARD_TIMEOUT_MS, BAY_LINK_REVERSE_CONFIRM_TIMEOUT_MS)
        if (any(type(value) is not int or not 0 < value < (1 << 29) for value in durations)
                or BAY_LINK_FORWARD_TIMEOUT_MS <= self.forward_ms
                or type(BAY_LINK_CONFIRMATIONS) is not int or BAY_LINK_CONFIRMATIONS < 1
                or type(self.require_reverse_pair) is not bool
                or type(self.require_dark_advance) is not bool
                or type(self.require_clear_exit) is not bool
                or type(BAY_LINK_REVERSE_DUTY) not in (int, float)
                or not 0 < BAY_LINK_REVERSE_DUTY <= 1):
            raise ValueError("Invalid adjacent bay link configuration")
        self.first_side = first_side
        self.second_side = "RIGHT" if first_side == "LEFT" else "LEFT"
        self.phase = "REVERSE"
        self.reverse_pause_ms = PIVOT_STOP_MS
        self.started = now
        self.samples = 0
        self.pivot = None
        self.label = "BAY LINK REVERSE"

    def step(self, drive, clock, now, pattern, output):
        elapsed = clock.diff_ms(now, self.started)
        if self.phase == "REVERSE":
            if elapsed < self.reverse_pause_ms:
                drive.stop()
            elif elapsed < self.reverse_pause_ms + self.reverse_ms:
                drive.write(-BAY_LINK_REVERSE_DUTY, -BAY_LINK_REVERSE_DUTY)
            else:
                drive.stop()
                if self.require_reverse_pair:
                    self.phase = "REVERSE_CONFIRM"
                    self.started = now
                    self.label = "BAY LINK CONFIRM START LINE"
                    self.samples = 0
                else:
                    self._begin_first_pivot(now, output)
            return None
        if self.phase == "REVERSE_CONFIRM":
            drive.stop()
            if elapsed >= BAY_LINK_REVERSE_CONFIRM_TIMEOUT_MS:
                return "Bay link reverse ended without a stable front pair; stopped"
            self.samples = self.samples + 1 if pattern[:2] == (1, 1) else 0
            if self.samples >= BAY_LINK_CONFIRMATIONS:
                self._begin_first_pivot(now, output)
            return None
        if self.phase in ("FIRST_PIVOT", "SECOND_PIVOT"):
            result = self.pivot.step(drive, clock, now, pattern, output)
            if result != "DONE":
                return result
            drive.stop()
            if self.phase == "SECOND_PIVOT":
                output("Bay link: next spur aligned at stable %s" % (
                    "1100" if self.require_clear_exit else "front pair HIGH"))
                return "DONE"
            self.phase = "ADVANCE"
            self.started = now
            self.samples = 0
            self.label = "BAY LINK ADVANCE TO DARK"
            if self.require_dark_advance:
                output("Bay link: front pair found; advance at least %d ms, then require 0000" %
                       self.forward_ms)
            else:
                self.label = "BAY LINK TIMED ADVANCE"
                output("Bay link: front pair found; advance %d ms, then pivot in place" %
                       self.forward_ms)
            drive.write(FOLLOW_DUTY, RIGHT_FOLLOW_DUTY)
            return None
        if self.phase == "ADVANCE":
            if elapsed >= BAY_LINK_FORWARD_TIMEOUT_MS:
                return "Bay link advance timed out before stable 0000; stopped"
            self.samples = self.samples + 1 if elapsed >= self.forward_ms and not any(pattern) else 0
            ready = (self.samples >= BAY_LINK_CONFIRMATIONS if self.require_dark_advance
                     else elapsed >= self.forward_ms)
            if ready:
                drive.stop()
                self.pivot = _BayLinkPivot(self.second_side, now,
                                          require_clear_sides=self.require_clear_exit)
                self.phase = "SECOND_PIVOT"
                self.label = self.pivot.label
                output("Bay link: %s; pivot %s to next spur" % (
                    "stable 0000" if self.require_dark_advance else "advance complete",
                    self.second_side))
            else:
                # This crosses the unmarked gap between spurs. Normal line-loss,
                # branch and front-steering logic must not take over this action.
                drive.write(FOLLOW_DUTY, RIGHT_FOLLOW_DUTY)
            return None
        return "Invalid bay link phase; stopped"

    def _begin_first_pivot(self, now, output):
        self.pivot = _BayLinkPivot(self.first_side, now)
        self.phase = "FIRST_PIVOT"
        self.label = self.pivot.label
        output("Bay link: pivot %s; ignore both side sensors" % self.first_side)

FIRST_COMPETITION_REVISION = "first-competition-v2-bay-links"

HOME_RESET_REVERSE_DUTY = REVERSE_DUTY

HOME_RESET_TIMEOUT_MS = 4000

HOME_RESET_CONFIRMATIONS = MARKER_CONFIRMATIONS

HOME_RESET_AXLE_MS = AXLE_ALIGN_MS

class _HomeReset:
    """Confirm the pivot towards the ramp and optionally reverse to stable 1111."""

    def __init__(self, side, now, reverse_to_start=True):
        self.pivot = _Pivot(side, now, axle_ms=HOME_RESET_AXLE_MS)
        self.reverse_to_start = reverse_to_start
        self.started = None
        self.samples = 0
        self.label = "HOME RESET PIVOT " + side

    def step(self, drive, clock, now, pattern, output):
        if self.started is None:
            result = self.pivot.step(drive, clock, now, pattern, output)
            if result != "DONE":
                return result
            drive.stop()
            if not self.reverse_to_start:
                return "DONE"
            self.started = now
            self.label = "HOME RESET REVERSE TO 1111"
            output("Facing ramp: reverse to stable 1111 before the next round")
        if clock.diff_ms(now, self.started) >= HOME_RESET_TIMEOUT_MS:
            return "Home reset timed out before stable 1111; stopped"
        if pattern == (1, 1, 1, 1):
            # Stop at the first candidate while confirming; do not back past it.
            drive.stop()
            self.samples += 1
            if self.samples >= HOME_RESET_CONFIRMATIONS:
                return "DONE"
        else:
            self.samples = 0
            drive.write(-HOME_RESET_REVERSE_DUTY, -HOME_RESET_REVERSE_DUTY)
        return None
core = _BundleNamespace()
for _bundle_name in ('SENSOR_GPIOS', 'POWERED_LEFT_FORWARD_SIGN', 'FORWARD_DUTY_BOOST', 'STRAIGHT_REVERSE_DUTY', 'PHYSICAL_PIVOT_DUTY', 'POWERED_ROUTE_REVISION', 'LOADING_BAY', 'DROPOFF_BAY', 'FOLLOW_DUTY', 'RIGHT_FOLLOW_DUTY', 'MAIN_FOLLOW_DUTY', 'MAIN_LINE_STAGES', 'ONE_SIDE_STEER', 'BAY_ONE_SIDE_STEER', 'BAY_PIVOT_EXTRA_MS', 'STEER_RAMP', 'STEER_STEP', 'POLL_MS', 'START_SIDE_IGNORE_MS', 'SIDE_CONFIRMATIONS', 'MARKER_CONFIRMATIONS', 'LINE_LOST_LIMIT_MS', 'RECOVER_INNER_DUTY', 'SIDE_SENSOR_TO_AXLE_CM', 'FOLLOW_SPEED_CM_PER_S', 'AXLE_ALIGN_MS', 'PIVOT_DUTY', 'PIVOT_STOP_MS', 'PIVOT_MIN_MS', 'PIVOT_CONFIRMATIONS', 'TURN_FRONT_PAIR_CONFIRMATIONS', 'PIVOT_PAIR_WINDOW_MS', 'PIVOT_DARK_MS', 'PIVOT_TIMEOUT_MS', 'REVERSE_DUTY', 'REVERSE_TIMEOUT_MS', 'DROPOFF_FORWARD_MS', 'DROPOFF_RELEASE_MS', 'DROPOFF_EXIT_PAUSE_MS', 'PICKUP_SPUR_MIN_MS', 'LOADING_REVERSE_MS', 'MAIN_LINE_PAIR_WINDOW_MS', 'TURN_180_LINE', 'TURN_180_MERGE_MS', 'TURN_180_LATE_MS', 'TURN_180_TIMEOUT_MS', 'pickup_branches', 'dropoff_branches', '_DualSideMarker', '_Pivot', '_PivotPlus', '_Turnaround', '_BayExit', '_STAGE_MESSAGES', 'GRIPPER_GPIO', 'GRIPPER_PWM_HZ', 'GRIPPER_MIN_US', 'GRIPPER_MAX_US', 'GRIPPER_SPAN_DEG', 'GRIPPER_WAIT_MS', 'PICKUP_CLOSE_WAIT_MS', 'GRIPPER_OPEN_DEG', 'GRIPPER_CLOSED_DEG', 'TILT_GPIO', 'TILT_DOWN_DEG', 'TILT_CARRY_DEG', 'TILT_STEP_MS', 'PICKUP_END_FORWARD_MS', '_valid_gripper_angles', 'ServoGripper', '_tilt', '_ForwardThen', '_GripThenMove', 'time', 'SystemClock', 'DirectionPwmMotor', 'write_reverse_duties', 'DifferentialDrive', 'DRIVE_MOTORS', 'DRIVE_PWM_HZ', 'read_drive_pattern', 'build_drive', 'open_gripper_before_route', 'BAY_LINK_REVERSE_MS', 'BAY_LINK_REVERSE_DUTY', 'BAY_LINK_FORWARD_MIN_MS', 'BAY_LINK_FORWARD_TIMEOUT_MS', 'BAY_LINK_REVERSE_CONFIRM_TIMEOUT_MS', 'BAY_LINK_REQUIRE_REVERSE_PAIR', 'BAY_LINK_REQUIRE_DARK_ADVANCE', 'BAY_LINK_REQUIRE_CLEAR_EXIT', 'BAY_LINK_CONFIRMATIONS', '_BayLinkPivot', '_BayLink', 'FIRST_COMPETITION_REVISION', 'HOME_RESET_REVERSE_DUTY', 'HOME_RESET_TIMEOUT_MS', 'HOME_RESET_CONFIRMATIONS', 'HOME_RESET_AXLE_MS', '_HomeReset'):
    if _bundle_name in globals():
        setattr(core, _bundle_name, globals()[_bundle_name])


MISSION_ORDER = (
    ("A", "L", "Loading 1"),
    ("A", "U", "Loading 2"),
    ("B", "L", "Loading 3"),
    ("B", "U", "Loading 4"),
)

def rack_slots(rack, level):
    if rack not in ("A", "B") or level not in ("L", "U"):
        raise ValueError("Use rack A/B and level L/U")
    return tuple("%s%d%s" % (rack, number, level) for number in range(1, 7))

AISLES = {
    "LEFT_LOWER": ("Loading 2", "Loading 1") + rack_slots("A", "L"),
    "RIGHT_LOWER": ("Loading 3", "Loading 4") + rack_slots("B", "L"),
    "CENTRE_UPPER_LEFT": rack_slots("A", "U"),
    "CENTRE_UPPER_RIGHT": rack_slots("B", "U"),
}

NODES = {
    "HOME": ("start_finish_junction", "L"),
    "BOX_RAMP_EDGE": ("start_box_boundary", "L"),
    "LEFT_CORNER": ("corner", "L"),
    "RIGHT_CORNER": ("corner", "L"),
    "LEFT_CAP": ("line_end", "L"),
    "RIGHT_CAP": ("line_end", "L"),
    "RAMP_FOOT": ("ramp", "L"),
    "RAMP_TOP": ("ramp", "U"),
    "CENTRE_CAP": ("line_end", "U"),
}

_edges = [("LEFT_CORNER", "HOME", "lower"),
          ("HOME", "RIGHT_CORNER", "lower"),
          ("HOME", "BOX_RAMP_EDGE", "inside_start_box"),
          ("BOX_RAMP_EDGE", "RAMP_FOOT", "ramp_approach"),
          ("RAMP_FOOT", "RAMP_TOP", "ramp")]

for _aisle, _corner, _cap in (("LEFT_LOWER", "LEFT_CORNER", "LEFT_CAP"),
                             ("RIGHT_LOWER", "RIGHT_CORNER", "RIGHT_CAP")):
    _previous = _corner
    for _station in AISLES[_aisle]:
        _junction = "J_" + _station
        NODES[_junction] = ("junction", "L")
        NODES[_station] = ("loading_area" if _station.startswith("Loading") else "rack", "L")
        _edges.append((_previous, _junction, "lower"))
        _edges.append((_junction, _station, "lower_spur"))
        _previous = _junction
    _edges.append((_previous, _cap, "lower"))

_previous = "RAMP_TOP"

for _number in range(1, 7):
    _junction = "J_UPPER_%d" % _number
    NODES[_junction] = ("junction", "U")
    _edges.append((_previous, _junction, "upper"))
    for _rack in ("A", "B"):
        _station = "%s%dU" % (_rack, _number)
        NODES[_station] = ("rack", "U")
        _edges.append((_junction, _station, "upper_spur"))
    _previous = _junction

_edges.append((_previous, "CENTRE_CAP", "upper"))

EDGES = tuple(_edges)

del _edges, _previous, _junction, _station, _rack, _number, _aisle, _corner, _cap

def neighbours(node):
    if node not in NODES:
        raise ValueError("Unknown field node")
    return tuple(b if a == node else a for a, b, surface in EDGES
                 if a == node or b == node)

def first_branch(aisle, station):
    """One-based branch count when travelling away from the start end."""
    return AISLES[aisle].index(station) + 1

def return_branches(aisle, station, destination):
    """Branches after leaving station, travelling towards the start end."""
    count = AISLES[aisle].index(station) - AISLES[aisle].index(destination)
    if count <= 0:
        raise ValueError("Destination must be nearer the start end")
    return count
field_map = _BundleNamespace()
for _bundle_name in ('MISSION_ORDER', 'rack_slots', 'AISLES', 'NODES', '_edges', '_previous', 'EDGES', 'neighbours', 'first_branch', 'return_branches'):
    if _bundle_name in globals():
        setattr(field_map, _bundle_name, globals()[_bundle_name])


REVISION = "competition-a-lower-v10-spur-end-guard"

START_FORWARD_MS = 600

AL_BAY_LINK_REVERSE_MS = 1800

AL_BAY_LINK_FORWARD_MS = 800

AL_PICKUP_TURN_CONTACTS = 4

PICKUP_REVERSE_MS = 1700

SPUR_RECOVERY_GUARD_MS = 2000

PICKUP_AREA_DUTY_BOOST = 0.05

AL_PICKUP_TURN_CONFIRMATIONS = core.TURN_FRONT_PAIR_CONFIRMATIONS

START_GRIPPER_OPEN_DEG = 180

TEST_PICKUP_BAY = 6

LEG_TIMEOUT_MS = 60000

SLOTS = field_map.rack_slots("A", "L")

AISLE = "LEFT_LOWER"

DESTINATION = "Loading 1"

def _swap_pattern(pattern):
    return (pattern[1], pattern[0], pattern[3], pattern[2])

def _swap_words(message):
    return message.replace("LEFT", "@SIDE@").replace("RIGHT", "LEFT").replace("@SIDE@", "RIGHT")

class _PickupDrive:
    """Apply the pickup-area boost to forward motion and report wheel commands."""

    def __init__(self, drive, in_pickup_area=None):
        self.drive = drive
        self.in_pickup_area = in_pickup_area
        self.last = (0, 0)

    def write(self, left, right):
        if left > 0 and right > 0 and self.in_pickup_area is not None and self.in_pickup_area():
            left = min(1.0, left + PICKUP_AREA_DUTY_BOOST)
            right = min(1.0, right + PICKUP_AREA_DUTY_BOOST)
        self.last = (left, right)
        self.drive.write(left, right)

    def write_reverse_duties(self, left, right):
        self.last = (left, right)
        core.write_reverse_duties(self.drive, left, right)

    def stop(self):
        self.last = (0, 0)
        self.drive.stop()

class _PickupReturnPivot:
    """Use front sensors only to align the loaded return turn."""

    def __init__(self, now, target_contacts=AL_PICKUP_TURN_CONTACTS, first_front=False):
        if type(target_contacts) is not int or target_contacts < 1:
            raise ValueError("Pickup turn contacts must be a positive integer")
        self.target_contacts = target_contacts
        self.started = now
        self.contacts = 0
        self.samples = 0
        self.dark_since = None
        self.first_front = first_front
        self.armed = target_contacts > 1 and not first_front
        self.label = "TURN 180 FRONT ONLY"

    def step(self, drive, clock, now, pattern, output):
        elapsed = clock.diff_ms(now, self.started)
        if elapsed < core.PIVOT_STOP_MS:
            drive.stop()
            return None
        if elapsed >= core.PIVOT_STOP_MS + core.TURN_180_TIMEOUT_MS:
            return "Pickup front-only turn timed out before %d confirmed front contacts; stopped" % self.target_contacts
        if self.first_front:
            # B1L has no intervening line. A single dark reading clears the starting line.
            if not (pattern[0] or pattern[1]):
                self.armed = True
            elif self.armed:
                self.contacts = 1
                output("B1L loaded turn: first front sensor on line, driving forward")
                return "DONE"
            drive.write(-core.PIVOT_DUTY, core.PIVOT_DUTY)
            return None
        front_pair = pattern[:2] == (1, 1)
        if front_pair:
            self.dark_since = None
            self.samples = min(self.samples + 1, AL_PICKUP_TURN_CONFIRMATIONS)
            if self.armed and self.samples >= AL_PICKUP_TURN_CONFIRMATIONS:
                self.contacts += 1
                self.armed = False
                output("Pickup front-only turn: front contact %d/%d; sides ignored" %
                       (self.contacts, self.target_contacts))
        else:
            self.samples = 0
            if pattern[:2] == (0, 0):
                if self.dark_since is None:
                    self.dark_since = now
                if clock.diff_ms(now, self.dark_since) >= core.PIVOT_DARK_MS:
                    self.armed = True
            else:
                self.dark_since = None
        minimum_done = elapsed >= core.PIVOT_STOP_MS + core.PIVOT_MIN_MS
        if (minimum_done and front_pair and
                self.samples >= AL_PICKUP_TURN_CONFIRMATIONS and
                self.contacts >= self.target_contacts):
            drive.stop()
            return "DONE"
        drive.write(-core.PIVOT_DUTY, core.PIVOT_DUTY)
        return None

class _PickupTurnaround(core._Turnaround):
    """Reverse for the configured powered duration before the loaded front-only turn."""

    def __init__(self, now, target_contacts=AL_PICKUP_TURN_CONTACTS, reverse_ms=PICKUP_REVERSE_MS, first_front=False):
        if type(target_contacts) is not int or target_contacts < 1:
            raise ValueError("Pickup turn contacts must be a positive integer")
        core._Turnaround.__init__(self, now, reverse_ms=reverse_ms, pause_ms=0)
        self.target_contacts = target_contacts
        self.first_front = first_front

    def step(self, drive, clock, now, pattern, output):
        turning = self.pivot is not None
        result = core._Turnaround.step(self, drive, clock, now, pattern, output)
        if not turning and self.pivot is not None:
            self.pivot = _PickupReturnPivot(now, self.target_contacts, self.first_front)
            self.label = self.pivot.label
            output("Pickup return: %d front HIGH contacts separated by LOW; ignore sides" % self.target_contacts)
        return result

class _DropoffExit:
    """Reverse straight to a fresh marker on either side."""

    def __init__(self, side, now):
        self.side = side
        self.started = now
        self.marker = None
        self.pivot = None
        self.label = "REVERSE"

    def step(self, drive, clock, now, pattern, output):
        if self.pivot is not None:
            return self.pivot.step(drive, clock, now, pattern, output)
        if clock.diff_ms(now, self.started) >= core.REVERSE_TIMEOUT_MS:
            return "Dropoff reverse timed out before a fresh side marker; stopped"
        side_lit = bool(pattern[2] or pattern[3])
        if self.marker is None:
            self.marker = core._DualSideMarker()
            # A marker under the stopped robot must clear before it can count again.
            self.marker.armed = not side_lit
        if not self.marker.observe(side_lit):
            drive.write(-core.REVERSE_DUTY, -core.REVERSE_DUTY)
            return None
        self.pivot = core._Pivot(self.side, now, axle_ms=0)
        self.label = self.pivot.label
        output("Dropoff: side marker confirmed, pivoting " + self.side)
        return self.pivot.step(drive, clock, now, pattern, output)

class _MirrorDrive:
    def __init__(self, drive):
        self.drive = drive

    def write(self, left, right):
        self.drive.write(right, left)

    def write_reverse_duties(self, left, right):
        core.write_reverse_duties(self.drive, right, left)

    def stop(self):
        self.drive.stop()

class _MirroredAction:
    """Reflect the original right-rack action without changing its implementation."""

    def __init__(self, action):
        self.action = action

    @property
    def label(self):
        return _swap_words(self.action.label)

    def step(self, drive, clock, now, pattern, output):
        result = self.action.step(_MirrorDrive(drive), clock, now, _swap_pattern(pattern),
                                  lambda message: output(_swap_words(message)))
        return None if result is None else _swap_words(result)

class _StartTurn:
    """Leave 1111 turning left; confirm the front pair after all-dark departure."""

    label = "START PIVOT LEFT"

    def __init__(self, now, require_side=False):
        self.pivot = core._Pivot("LEFT", now, axle_ms=0)
        self.require_side = require_side
        self.all_dark_seen = False
        self.samples = 0

    def step(self, drive, clock, now, pattern, output):
        self.all_dark_seen = self.all_dark_seen or not any(pattern)
        # Hide other lines from the pivot's completion detector. Its original
        # pause, dark guard, minimum time and timeout remain in force.
        eligible = self.all_dark_seen and pattern[:2] == (1, 1) and (
            not self.require_side or pattern[2:] == (0, 1))
        result = self.pivot.step(drive, clock, now,
                                 pattern if eligible else (0, 0, 0, 0), output)
        if result != "DONE":
            self.samples = 0
            return result
        self.samples += 1
        if self.samples >= core.TURN_FRONT_PAIR_CONFIRMATIONS:
            return "DONE"
        self.pivot._spin(drive)
        return None

class _StartDeparture:
    """Drive straight briefly, then start the existing AL left pivot."""

    def __init__(self, now, start_on_drive=False):
        if type(START_FORWARD_MS) is not int or not 0 <= START_FORWARD_MS < (1 << 29):
            raise ValueError("START_FORWARD_MS must be a non-negative tick-safe integer")
        self.started = None if start_on_drive else now
        self.turn = None
        self.label = "START FORWARD"

    def step(self, drive, clock, now, pattern, output):
        if self.started is None:
            # Do not consume powered travel time in console/startup delays.
            self.started = now
        if clock.diff_ms(now, self.started) < START_FORWARD_MS:
            drive.write(core.FOLLOW_DUTY, core.RIGHT_FOLLOW_DUTY)
            return None
        if self.turn is None:
            # Pivot timers and departure evidence begin after the forward drive.
            self.turn = _StartTurn(now)
            self.label = self.turn.label
            output("Start forward complete: pivot LEFT; confirm front pair, ignore sides")
        return self.turn.step(drive, clock, now, pattern, output)

class _BranchCounter:
    """Count a stable side-high once, rearming only on stable side clearance."""

    high_confirmations = core.SIDE_CONFIRMATIONS

    def __init__(self):
        self.count = 0
        self.clear_samples = 0
        self.high_samples = 0
        self.armed = False

    def observe(self, pattern, side):
        front_left, front_right, left, right = pattern
        if not (front_left or front_right):
            self.clear_samples = 0
            self.high_samples = 0
            return False
        seen = right and not left if side == "RIGHT" else left and not right
        if not (left or right):
            self.clear_samples = min(self.clear_samples + 1, core.SIDE_CONFIRMATIONS)
            self.armed = self.armed or self.clear_samples == core.SIDE_CONFIRMATIONS
            self.high_samples = 0
        else:
            self.clear_samples = 0
            self.high_samples = self.high_samples + 1 if self.armed and seen else 0
            if self.high_samples >= self.high_confirmations:
                self.count += 1
                self.armed = False
                self.high_samples = 0
                return True
        return False

class CompetitionController:
    """One bounded control tick; all left/right labels are physical robot sides.

    Optional detector(bay_name) returns True (magnet), False (empty), or None
    (uncertain). A detector overrides TEST_PICKUP_BAY. Uncertainty stops the run;
    no GPIO, polarity threshold or secured-grip evidence is invented here.
    """

    slots = SLOTS
    spur_min_ms_by_bay = {}
    pickup_turn_contacts = AL_PICKUP_TURN_CONTACTS

    def _loaded_turn_contacts(self):
        return 1 if self.slots[self.bay - 1] in ("A1L", "B1L") else self.pickup_turn_contacts

    def __init__(self, drive, clock, gripper, output=print,
                 test_pickup_bay=TEST_PICKUP_BAY, detector=None):
        if test_pickup_bay is not None and (type(test_pickup_bay) is not int
                                         or not 1 <= test_pickup_bay <= 6):
            raise ValueError("Test pickup bay must be None or an integer in 1..6")
        self.reverse_drive = _PickupDrive(drive, self._in_pickup_area)
        self.drive = self.reverse_drive
        self.clock = clock
        self.gripper = gripper
        self.output = output
        self.test_pickup_bay = test_pickup_bay
        self.detector = detector
        self.stage = "READY"
        self.terminal = None
        self.bay = 1
        self.pickup_commanded = False
        self.dropoff_commanded = False
        self.route_complete = False
        self.action = None
        self.next_stage = None
        self.next_bay = None
        self.departure_started = None
        self._reset(clock.now_ms())

    def _in_pickup_area(self):
        return (self.stage in ("SPUR_IN", "SPUR_EXIT", "COUNT_NEXT")
                or (self.action is not None and self.next_stage == "SPUR_IN"))

    def _reset(self, now):
        self.stage_started = now
        self.steer = 0
        self.lost_since = None
        self.last_front_side = None
        self.branch = _BranchCounter()
        self.end_samples = 0
        self._reset_spur_evidence()
        self.exit_sides_clear = False
        self.exit_left_seen = None
        self.exit_right_seen = None
        self.corner_samples = 0
        self.start_cross_seen = False
        self.start_left_seen = False
        self.start_right_seen = False
        self.start_high_samples = 0
        self.start_clear_samples = 0
        self.finish_cross = core._DualSideMarker()
        self.finish_seen = False
        self.finish_samples = 0

    def _observe_start_sides(self, pattern):
        """Consume each side's first box-edge observation, including staggered flashes."""
        self.start_left_seen = self.start_left_seen or bool(pattern[2])
        self.start_right_seen = self.start_right_seen or bool(pattern[3])
        self.start_cross_seen = self.start_left_seen and self.start_right_seen
        return self.start_cross_seen

    def _stage(self, stage, now):
        self.stage = stage
        self._reset(now)
        self.output("STAGE " + stage + " | " + SLOTS[self.bay - 1])

    def _begin(self, action, next_stage):
        self.action = action
        self.next_stage = next_stage
        self.drive.stop()

    def _pivot(self, physical_side, now, bay=False):
        # The source route travelled on the right rack. Reflect its commands,
        # inputs and labels together so its timing and sweep logic stay intact.
        canonical = "LEFT" if physical_side == "RIGHT" else "RIGHT"
        pivot = core._Pivot(canonical, now)
        if bay:
            pivot = core._PivotPlus(pivot, core.BAY_PIVOT_EXTRA_MS)
        return _MirroredAction(pivot)

    def stop(self, message="Stopped"):
        if self.terminal is None:
            self.terminal = message
            self.stage = "STOPPED"
            self.action = None
            self.next_bay = None
        self.drive.stop()
        return self.terminal

    def start(self, pattern):
        self.drive.stop()
        if self.stage != "READY":
            raise ValueError("Create a new controller for a deliberate new run")
        if tuple(pattern) != (1, 1, 1, 1):
            return self.stop("Start facing the ramp with all four sensors HIGH; stopped")
        if self.gripper is None:
            return self.stop("A configured gripper port is required; stopped")
        now = self.clock.now_ms()
        self._stage("START_ALIGN", now)
        self._begin(_StartDeparture(now), "DEPART")
        self.output("Starting facing the ramp: forward %d ms, then pivot LEFT; confirm stable front pair, ignore sides" % START_FORWARD_MS)
        if self.detector is None:
            self.output("TEST selection: %s; no magnetic detection or grip verification" %
                        ("no pickup" if self.test_pickup_bay is None
                         else SLOTS[self.test_pickup_bay - 1]))
        return None

    def _bay_link(self, side, now, reverse_ms=None):
        duration = AL_BAY_LINK_FORWARD_MS
        self.output("Bay link %d/5: advance %d ms after %s alignment" % (self.bay, duration, side))
        return core._BayLink(side, now, forward_ms=duration,
                             reverse_ms=AL_BAY_LINK_REVERSE_MS if reverse_ms is None else reverse_ms,
                             require_reverse_pair=False, require_dark_advance=False,
                             require_clear_exit=False)

    def _spur_entry_guard_active(self, now):
        return (self.stage == "SPUR_IN" and
                self.clock.diff_ms(now, self.stage_started) < SPUR_RECOVERY_GUARD_MS)

    def _observe_spur_end(self, pattern, now):
        """Return None on the line, False while stopped/confirming, True at its end."""
        fl, fr = pattern[:2]
        if fl or fr:
            if self.spur_visible_at is not None:
                self.spur_visible_ms += self.clock.diff_ms(now, self.spur_visible_at)
            self.spur_visible_at = now
            self.spur_pair_seen = self.spur_pair_seen or bool(fl and fr)
            self.spur_end_armed = self.spur_pair_seen and self.spur_visible_ms >= self.spur_min_ms
            self.end_samples = 0
            return None
        self.spur_visible_at = None
        if not self.spur_end_armed:
            return None
        self.drive.stop()
        self.end_samples += 1
        return self.end_samples >= core.MARKER_CONFIRMATIONS

    def _observe_spur_exit(self, pattern, now):
        """Ignore turn-held side inputs, then identify the fresh main-aisle pair."""
        left, right = pattern[2:]
        if self.pickup_commanded and not self.exit_sides_clear:
            if not (left or right):
                self.exit_sides_clear = True
            return False
        if left:
            self.exit_left_seen = now
        if right:
            self.exit_right_seen = now
        return (self.exit_left_seen is not None and self.exit_right_seen is not None
                and abs(self.clock.diff_ms(self.exit_left_seen, self.exit_right_seen))
                <= core.MAIN_LINE_PAIR_WINDOW_MS)

    def _at_spur_end(self, now):
        bay_name = SLOTS[self.bay - 1]
        if self.detector is None:
            take = self.bay == self.test_pickup_bay
            self.output("%s line end: TEST selection %s" % (bay_name, "PICK" if take else "SKIP"))
        else:
            take = self.detector(bay_name)
            if type(take) is not bool:
                return self.stop("%s magnetic reading uncertain or invalid; stopped" % bay_name)
            self.output("%s magnetic detector: %s" % (bay_name, "MAGNET" if take else "EMPTY"))
        if take:
            self.pickup_commanded = True
            factory = lambda started: _PickupTurnaround(started, self._loaded_turn_contacts())
            grip = core._GripThenMove(self.gripper, "CLOSE", factory, now)
            # A6L front-pair loss is the pickup position: close while stopped.
            # Earlier selections retain their original extra approach.
            action = (core._ForwardThen(core.PICKUP_END_FORWARD_MS, grip, now)
                      if self.bay != 6 and core.PICKUP_END_FORWARD_MS > 0 else grip)
        elif self.bay < 6:
            self.next_bay = self.bay + 1
            action = self._bay_link("LEFT", now)
            self.output("Direct bay link: %s -> %s | %s then %s" %
                        (bay_name, SLOTS[self.next_bay - 1], action.first_side, action.second_side))
            self._begin(action, "SPUR_IN")
            return None
        else:
            action = core._Turnaround(now)
        self._begin(_MirroredAction(action) if take else action, "SPUR_EXIT")
        return None

    def _reset_spur_evidence(self):
        self.spur_min_ms = self.spur_min_ms_by_bay.get(self.bay, core.PICKUP_SPUR_MIN_MS)
        self.spur_end_armed = False
        self.spur_pair_seen = False
        self.spur_visible_ms = 0
        self.spur_visible_at = None

    def _recover_line(self):
        if self.stage == "SPUR_IN":
            self._reset_spur_evidence()
        duty = -core.PIVOT_DUTY if self.last_front_side == "LEFT" else core.PIVOT_DUTY
        self.drive.write(duty, -duty)

    def _follow(self, pattern, now):
        fl, fr, left, right = pattern
        if fl or fr:
            self.lost_since = None
            self.last_front_side = "LEFT" if not fr else "RIGHT" if not fl else None
            error = fr - fl
            if error:
                target = error * (core.BAY_ONE_SIDE_STEER if self.stage == "SPUR_IN"
                                  else core.ONE_SIDE_STEER)
                self.steer = max(self.steer - core.STEER_RAMP,
                                 min(self.steer + core.STEER_RAMP, target))
            else:
                self.steer = max(self.steer - core.STEER_STEP,
                                 min(self.steer + core.STEER_STEP, 0))
            base = (core.MAIN_FOLLOW_DUTY if self.stage in (
                "DEPART", "TO_FIRST_CORNER", "COUNT_FIRST", "COUNT_NEXT", "COUNT_LOADING",
                "TO_HOME_CORNER", "TO_FINISH") else core.FOLLOW_DUTY)
            self.drive.write(base + self.steer, base - self.steer)
        else:
            if self.lost_since is None:
                self.lost_since = now
            if self.clock.diff_ms(now, self.lost_since) >= core.LINE_LOST_LIMIT_MS:
                return self.stop("Front sensors off the line for too long; stopped | %s | %s" %
                                 (self.stage, SLOTS[self.bay - 1]))
            self.steer = max(self.steer - core.STEER_STEP,
                             min(self.steer + core.STEER_STEP, 0))
            if (self.last_front_side and not self._spur_entry_guard_active(now)
                    and self.stage not in ("DEPART", "TO_FIRST_CORNER", "TO_HOME_CORNER", "SPUR_EXIT")):
                self._recover_line()
            else:
                self.drive.write(core.FOLLOW_DUTY + self.steer,
                                 core.RIGHT_FOLLOW_DUTY - self.steer)
        return None

    def step(self, pattern):
        """Return None while running, otherwise a latched terminal message."""
        try:
            return self._step(tuple(pattern))
        except BaseException:
            self.stop("Controller error; stopped")
            raise

    def _step(self, pattern):
        if self.terminal is not None:
            self.drive.stop()
            return self.terminal
        if len(pattern) != 4 or any(type(v) is not int or v not in (0, 1) for v in pattern):
            return self.stop("Invalid line sensor reading; stopped")
        if self.stage == "READY":
            return self.stop("Explicit start required; stopped")
        now = self.clock.now_ms()
        if self.action is not None:
            result = self.action.step(self.drive, self.clock, now, pattern, self.output)
            if result == "DONE":
                self.action = None
                if self.next_bay is not None:
                    self.bay = self.next_bay
                    self.next_bay = None
                self._stage(self.next_stage, now)
                if self.stage == "DEPART":
                    self.departure_started = now
                if self.stage == "SPUR_EXIT" and self.pickup_commanded:
                    core._tilt(self.gripper, "tilt_carry")
                if self.stage == "TO_HOME_CORNER":
                    self.dropoff_commanded = self.pickup_commanded
                self.drive.write(core.FOLLOW_DUTY, core.RIGHT_FOLLOW_DUTY)
                if self.stage == "SPUR_IN":
                    self.stage_started = self.clock.now_ms()
            elif result is not None:
                return self.stop(result)
            return None
        if self.clock.diff_ms(now, self.stage_started) >= LEG_TIMEOUT_MS:
            return self.stop(self.stage + " stage timed out; stopped")
        fl, fr, left, right = pattern
        if self.stage == "DEPART":
            # Ignore the start crossing once; starting 1111 belonged to START_ALIGN.
            if not self.start_cross_seen:
                self._observe_start_sides(pattern)
            else:
                self.start_clear_samples = self.start_clear_samples + 1 if not (left or right) else 0
                if self.start_clear_samples >= core.MARKER_CONFIRMATIONS:
                    self.output("Start crossing passed: side flash ignored")
                    self._stage("TO_FIRST_CORNER", now)
        elif self.stage in ("TO_FIRST_CORNER", "TO_HOME_CORNER"):
            side = "RIGHT" if self.stage == "TO_FIRST_CORNER" else "LEFT"
            side_high = right and not left if side == "RIGHT" else left and not right
            if (self.stage == "TO_FIRST_CORNER" and self.clock.diff_ms(now, self.departure_started)
                    < core.START_SIDE_IGNORE_MS):
                side_high = False
            self.corner_samples = self.corner_samples + 1 if not (fl or fr) and side_high else 0
            if self.corner_samples >= core.SIDE_CONFIRMATIONS:
                target = "COUNT_FIRST" if self.stage == "TO_FIRST_CORNER" else "TO_FINISH"
                self.output("Corner: pivoting " + side)
                self._begin(self._pivot(side, now), target)
                return None
        elif self.stage in ("COUNT_FIRST", "COUNT_NEXT", "COUNT_LOADING"):
            side = "LEFT" if self.stage == "COUNT_LOADING" else "RIGHT"
            target = (field_map.first_branch(AISLE, "A1L") if self.stage == "COUNT_FIRST"
                      else field_map.return_branches(AISLE, SLOTS[self.bay - 1], DESTINATION)
                      if self.stage == "COUNT_LOADING" else 1)
            if self.branch.observe(pattern, side):
                self.output("%s branch %d/%d -> %s" % (side, self.branch.count, target,
                            DESTINATION if self.stage == "COUNT_LOADING" else SLOTS[self.bay - 1]))
                if self.branch.count == target:
                    target_stage = "LOADING_FORWARD" if self.stage == "COUNT_LOADING" else "SPUR_IN"
                    self.output("Pivoting %s into %s" % (side, DESTINATION
                                if target_stage == "LOADING_FORWARD" else SLOTS[self.bay - 1]))
                    self._begin(self._pivot(side, now, bay=target_stage == "SPUR_IN"), target_stage)
                    return None
        elif self.stage == "SPUR_IN":
            ended = self._observe_spur_end(pattern, now)
            if ended is not None:
                if ended:
                    return self._at_spur_end(now)
                return None
        elif self.stage == "SPUR_EXIT":
            if self._observe_spur_exit(pattern, now):
                if self.pickup_commanded or self.bay == 6:
                    self.output("%s exit: LEFT towards Loading 1" % SLOTS[self.bay - 1])
                    self._begin(self._pivot("LEFT", now), "COUNT_LOADING")
                else:
                    self.bay += 1
                    self.output("Rack exit: RIGHT towards " + SLOTS[self.bay - 1])
                    self._begin(self._pivot("RIGHT", now), "COUNT_NEXT")
                return None
        elif self.stage == "LOADING_FORWARD":
            if self.clock.diff_ms(now, self.stage_started) < core.DROPOFF_FORWARD_MS:
                self.drive.write(core.FOLLOW_DUTY, core.RIGHT_FOLLOW_DUTY)
            else:
                factory = lambda started: _DropoffExit("RIGHT", started)
                action = (core._GripThenMove(self.gripper, "OPEN", factory, now)
                          if self.pickup_commanded else factory(now))
                self._begin(action, "TO_HOME_CORNER")
            return None
        elif self.stage == "TO_FINISH":
            if not self.finish_seen:
                self.finish_seen = self.finish_cross.observe(bool(left and right))
            elif pattern == (1, 1, 1, 0):
                self.finish_samples += 1
                if self.finish_samples >= core.MARKER_CONFIRMATIONS:
                    self.route_complete = True
                    return self.stop("Start area marker detected; route test complete; stopped")
            else:
                self.finish_samples = 0
        return self._follow(pattern, now)
lower = _BundleNamespace()
for _bundle_name in ('REVISION', 'START_FORWARD_MS', 'AL_BAY_LINK_REVERSE_MS', 'AL_BAY_LINK_FORWARD_MS', 'AL_PICKUP_TURN_CONTACTS', 'PICKUP_REVERSE_MS', 'SPUR_RECOVERY_GUARD_MS', 'PICKUP_AREA_DUTY_BOOST', 'AL_PICKUP_TURN_CONFIRMATIONS', 'START_GRIPPER_OPEN_DEG', 'TEST_PICKUP_BAY', 'LEG_TIMEOUT_MS', 'SLOTS', 'AISLE', 'DESTINATION', '_swap_pattern', '_swap_words', '_PickupDrive', '_PickupReturnPivot', '_PickupTurnaround', '_DropoffExit', '_MirrorDrive', '_MirroredAction', '_StartTurn', '_StartDeparture', '_BranchCounter', 'CompetitionController'):
    if _bundle_name in globals():
        setattr(lower, _bundle_name, globals()[_bundle_name])


lower.core = core
lower.field_map = field_map

core = lower.core

COMMON_REVISION = "competition-routes-v9-spur-end-guard"

def opposite(side):
    return "RIGHT" if side == "LEFT" else "LEFT"

class BranchCounter(lower._BranchCounter):
    """Upper rows have branches on both sides; a bilateral row counts once."""

    def __init__(self, bilateral=False):
        lower._BranchCounter.__init__(self)
        self.bilateral = bilateral

    def observe(self, pattern, side):
        if not self.bilateral:
            return lower._BranchCounter.observe(self, pattern, side)
        fl, fr, left, right = pattern
        if not (fl or fr):
            self.clear_samples = 0
            self.high_samples = 0
            return False
        seen = left if side == "LEFT" else right
        if not (left or right):
            self.clear_samples = min(self.clear_samples + 1, core.SIDE_CONFIRMATIONS)
            self.armed = self.armed or self.clear_samples == core.SIDE_CONFIRMATIONS
            self.high_samples = 0
        else:
            self.clear_samples = 0
            self.high_samples = self.high_samples + 1 if self.armed and seen else 0
            if self.high_samples >= core.SIDE_CONFIRMATIONS:
                self.count += 1
                self.armed = False
                self.high_samples = 0
                return True
        return False

class BothSidesGate:
    """A fresh crossing requires both sides clear, then both HIGH stably."""

    def __init__(self):
        self.armed = False
        self.clear = 0
        self.high = 0

    def observe(self, pattern):
        left, right = pattern[2:]
        if not (left or right):
            self.clear = min(self.clear + 1, core.SIDE_CONFIRMATIONS)
            self.armed = self.armed or self.clear == core.SIDE_CONFIRMATIONS
        else:
            self.clear = 0
        self.high = self.high + 1 if self.armed and left and right else 0
        return self.high >= core.MARKER_CONFIRMATIONS

AU1_LOCK_MS = 5000

BOX_EDGE_IGNORE_AFTER_ROW_MS = 3000

LOADING_4_BACKOFF_MS = 300

UPPER_PICKUP_REVERSE_MS = 1000

AU_EXIT_FORWARD_MS = 600

class _UpperAExit:
    """Back out to either side marker, stop, advance and align left for descent."""

    def __init__(self, now):
        self.started = now
        self.samples = 0
        self.pivot = None
        self.label = "AU REVERSE TO MAIN LINE"

    def step(self, drive, clock, now, pattern, output):
        if self.samples < core.MARKER_CONFIRMATIONS:
            if clock.diff_ms(now, self.started) >= core.REVERSE_TIMEOUT_MS:
                return "A upper reverse timed out before main-line confirmation; stopped"
            if any(pattern[2:]):
                drive.stop()
                self.samples += 1
            else:
                self.samples = 0
                drive.write(-core.REVERSE_DUTY, -core.REVERSE_DUTY)
            return None
        if self.pivot is None:
            self.pivot = core._Pivot("LEFT", now, axle_ms=AU_EXIT_FORWARD_MS)
        self.label = ("AU ADVANCE" if clock.diff_ms(now, self.pivot.started) < AU_EXIT_FORWARD_MS
                      else self.pivot.label)
        return self.pivot.step(drive, clock, now, pattern, output)

class RouteController(lower.CompetitionController):
    """Profile-specific route using the original pivot, reverse and servo actions."""

    loading_branches_after_gap = {}

    def __init__(self, profile, drive, clock, gripper, output=print,
                 test_pickup_bay=6, detector=None):
        rack, level, destination = profile["rack"], profile["level"], profile["destination"]
        if (rack, level, destination) not in field_map.MISSION_ORDER:
            raise ValueError("Profile must match the recorded rack/level/destination plan")
        if type(profile["leg_timeout_ms"]) is not int or not 0 < profile["leg_timeout_ms"] < (1 << 29):
            raise ValueError("Invalid per-stage timeout")
        if not 0 < profile["ramp_duty"] <= 1 - core.ONE_SIDE_STEER:
            raise ValueError("Ramp duty must leave room for the original steering correction")
        self.profile = dict(profile)
        self.waiting_for_loading_gap = False
        self.loading_backoff_started = None
        self.box_edge_after_count = False
        self.pickup_turn_contacts = self.profile.get("pickup_turn_contacts", lower.AL_PICKUP_TURN_CONTACTS)
        if type(self.pickup_turn_contacts) is not int or self.pickup_turn_contacts < 1:
            raise ValueError("Pickup turn contacts must be a positive integer")
        self.rack = rack
        self.upper = level == "U"
        self.slots = field_map.rack_slots(rack, level)
        self.destination = destination
        self.outer_aisle = "LEFT_LOWER" if rack == "A" else "RIGHT_LOWER"
        self.first_bay_branches = 1 if self.upper else field_map.first_branch(self.outer_aisle, self.slots[0])
        # Facing north: upper A is left, upper B right; lower racks are inward.
        self.spur_side = ("LEFT" if rack == "A" else "RIGHT") if self.upper else (
            "RIGHT" if rack == "A" else "LEFT")
        self.unload_side = self.profile.get("unload_side", opposite(self.spur_side))
        if self.unload_side not in ("LEFT", "RIGHT"):
            raise ValueError("Unloading branch side must be LEFT or RIGHT")
        self.outer_inward = "RIGHT" if rack == "A" else "LEFT"
        self.home_corner = opposite(self.outer_inward)
        self.start_side = "LEFT" if rack == "A" else "RIGHT"
        lower.CompetitionController.__init__(self, drive, clock, gripper, output,
                                             test_pickup_bay, detector)

    def _reset(self, now):
        lower.CompetitionController._reset(self, now)
        self.branch = BranchCounter(self.upper and self.stage in (
            "COUNT_FIRST", "COUNT_NEXT", "COUNT_DOWN_ROWS"))
        if self.stage == "COUNT_LOADING":
            # For gap-based routes the clear aisle itself arms the first branch.
            self.branch.armed = self.destination in self.loading_branches_after_gap
            self.branch.high_confirmations = self.profile.get("unload_branch_confirmations", core.SIDE_CONFIRMATIONS)
        self.crossing = BothSidesGate()

    def _stage(self, stage, now):
        self.box_edge_after_count = self.stage == "COUNT_DOWN_ROWS" and stage in ("TO_BOX_EDGE", "TO_RAMP_BASE")
        self.stage = stage
        self._reset(now)
        self.output("STAGE %s | %s | %s" % (stage, self.slots[self.bay - 1], self.destination))

    def _leg_timed_out(self, pattern, now):
        return self.clock.diff_ms(now, self.stage_started) >= self.profile["leg_timeout_ms"]

    def _resume_forward(self, pattern, now):
        self.drive.write(core.FOLLOW_DUTY, core.RIGHT_FOLLOW_DUTY)

    def _pivot(self, physical_side, now, bay=False):
        action = core._Pivot(physical_side, now)
        return core._PivotPlus(action, core.BAY_PIVOT_EXTRA_MS) if bay else action

    def _dropoff_departure(self):
        return ("RIGHT" if self.rack == "A" else "LEFT"), "TO_HOME_CORNER"

    def _reflect(self, action, mirrored):
        return lower._MirroredAction(action) if mirrored else action

    def start(self, pattern):
        self.drive.stop()
        if self.stage != "READY":
            raise ValueError("Create a new controller for a deliberate new run")
        if tuple(pattern) != (1, 1, 1, 1):
            return self.stop("Start facing the ramp with all four sensors HIGH; stopped")
        if self.gripper is None:
            return self.stop("A configured gripper port is required; stopped")
        now = self.clock.now_ms()
        if self.upper:
            self._stage("BOX_DEPART", now)
            self.output("Upper departure: 1111 -> sides clear -> box edge -> sides clear; then count rows")
        else:
            self._stage("START_ALIGN", now)
            self._begin(self._reflect(lower._StartDeparture(now, start_on_drive=True),
                                     self.start_side == "RIGHT"), "DEPART")
            self.output("Start forward %d ms, then pivot %s; confirm fronts, ignore departure crossing" %
                        (lower.START_FORWARD_MS, self.start_side))
        if self.detector is None:
            self.output("TEST pickup: %s; no magnetic detection or secured-grip evidence" %
                        ("none" if self.test_pickup_bay is None else self.slots[self.test_pickup_bay - 1]))
        return None

    def start_from_ramp(self, pattern, *, heading_confirmed=False):
        """Start an upper rack (A, or B mirrored) from the heading confirmed by the home pivot."""
        if self.stage != "READY":
            raise ValueError("Create a new controller for a deliberate new run")
        if not self.upper or not (heading_confirmed or any(pattern[:2])) or self.gripper is None:
            return self.stop("%s needs a confirmed ramp heading and gripper; stopped" %
                             self.profile["name"])
        now = self.clock.now_ms()
        self._stage("AU1_LOCK", now)
        self.output("Ramp heading confirmed: follow for 5 seconds before accepting the first fresh AU1 row")
        return self._follow(pattern, now)

    def _track_loading_gap(self, pattern, now):
        if (self.loading_clear_since is not None
                and self.clock.diff_ms(now, self.loading_clear_since) >= self.loading_gap_ms):
            self.waiting_for_loading_gap = False
            self.output("B lower rack cleared: next RIGHT branch is Loading 4")
        elif pattern[2] or pattern[3]:
            self.loading_clear_since = None
        elif self.loading_clear_since is None:
            self.loading_clear_since = now

    def _loading_branch_count(self):
        if self.destination in self.loading_branches_after_gap:
            return self.loading_branches_after_gap[self.destination]
        base = field_map.return_branches(self.outer_aisle, self.slots[self.bay - 1], self.destination)
        adjustment = self.profile.get("unload_branch_adjustment", 0)
        if type(adjustment) is not int or base + adjustment < 0:
            raise ValueError("Invalid observed unloading branch count")
        return base + adjustment

    def _loading_branch_target(self):
        count = self._loading_branch_count()
        if count == 0:
            raise ValueError("Invalid observed unloading branch count")
        return count

    def _at_spur_end(self, now, reversing=False):
        name = self.slots[self.bay - 1]
        take = self.bay == self.test_pickup_bay if self.detector is None else self.detector(name)
        if type(take) is not bool:
            return self.stop(name + " magnetic reading uncertain or invalid; stopped")
        self.output("%s line end: %s %s" % (name, "TEST" if self.detector is None else "DETECTOR",
                                           "PICK" if take else "SKIP"))
        if take:
            self.pickup_commanded = True
            reverse_ms = UPPER_PICKUP_REVERSE_MS if self.upper else lower.PICKUP_REVERSE_MS
            factory = lambda started: lower._PickupTurnaround(
                started, self._loaded_turn_contacts(), reverse_ms, first_front=(name == "B1L"))
            au_exit = self.profile["rack"] == "A" and self.upper
            action = core._GripThenMove(self.gripper, "CLOSE", _UpperAExit if au_exit else factory, now)
            if self.bay != 6 and core.PICKUP_END_FORWARD_MS > 0:
                action = core._ForwardThen(core.PICKUP_END_FORWARD_MS, action, now)
            if au_exit:
                self._begin(action, "COUNT_DOWN_ROWS" if self.bay > 1 else "TO_BOX_EDGE")
                return None
        elif self.bay < 6:
            self.next_bay = self.bay + 1
            action = self._bay_link(opposite(self.spur_side), now)
            self.output("Direct bay link: %s -> %s | %s then %s" %
                        (name, self.slots[self.next_bay - 1], action.first_side, action.second_side))
            if reversing:
                action.reverse_pause_ms = 0
                self.action, self.next_stage = action, "SPUR_IN"
            else:
                self._begin(action, "SPUR_IN")
            return None
        else:
            action = core._Turnaround(now)
            if reversing:
                action.pause_ms = 0
                action.reverse_started = now
                mirrored = self.spur_side == "RIGHT" and self.upper
                self.action, self.next_stage = self._reflect(action, mirrored), "SPUR_EXIT"
                return None
        # Keep the left search when A lower finishes scanning an empty rack.
        mirrored = self.spur_side == "RIGHT" and (take or self.upper)
        self._begin(self._reflect(action, mirrored), "SPUR_EXIT")
        return None

    def _follow(self, pattern, now):
        # Preserve front-sensor ramp/fade and recovery; use the profile's explicit
        # provisional ramp duty where the vehicle may still be on the slope.
        if self.upper and self.stage in ("AU1_LOCK", "BOX_DEPART", "BOX_EXIT_CROSS", "BOX_EXIT_CLEAR",
                                        "COUNT_FIRST", "COUNT_DOWN_ROWS", "TO_BOX_EDGE",
                                        "BOX_RETURN_CLEAR", "TO_RAMP_BASE"):
            base = self.profile["ramp_duty"]
        else:
            base = (core.MAIN_FOLLOW_DUTY if self.stage in (
                "DEPART", "TO_FIRST_CORNER", "COUNT_FIRST", "COUNT_NEXT", "COUNT_LOADING",
                "TO_OUTER_CORNER", "COUNT_OUTER_LOADING", "TO_HOME_CORNER", "TO_FINISH")
                    else core.FOLLOW_DUTY)
        fl, fr = pattern[:2]
        if fl or fr:
            self.lost_since = None
            self.last_front_side = "LEFT" if not fr else "RIGHT" if not fl else None
            error = fr - fl
            if error:
                target = error * (core.BAY_ONE_SIDE_STEER if self.stage == "SPUR_IN"
                                  else core.ONE_SIDE_STEER)
                self.steer = max(self.steer - core.STEER_RAMP,
                                 min(self.steer + core.STEER_RAMP, target))
            else:
                self.steer = max(self.steer - core.STEER_STEP,
                                 min(self.steer + core.STEER_STEP, 0))
            self.drive.write(base + self.steer, base - self.steer)
        else:
            if self.lost_since is None:
                self.lost_since = now
            if self.clock.diff_ms(now, self.lost_since) >= core.LINE_LOST_LIMIT_MS:
                return self.stop("Front sensors off the line for too long; stopped | %s | %s" %
                                 (self.stage, self.slots[self.bay - 1]))
            self.steer = max(self.steer - core.STEER_STEP,
                             min(self.steer + core.STEER_STEP, 0))
            if (self.last_front_side and not self._spur_entry_guard_active(now)
                    and self.stage not in ("DEPART", "TO_FIRST_CORNER", "TO_HOME_CORNER",
                                           "TO_OUTER_CORNER", "SPUR_EXIT", "AU1_LOCK")):
                self._recover_line()
            else:
                self.drive.write(core.FOLLOW_DUTY + self.steer, core.RIGHT_FOLLOW_DUTY - self.steer)
        return None

    def _step(self, pattern):
        if self.terminal is not None:
            self.drive.stop()
            return self.terminal
        if len(pattern) != 4 or any(type(v) is not int or v not in (0, 1) for v in pattern):
            return self.stop("Invalid line sensor reading; stopped")
        if self.stage == "READY":
            return self.stop("Explicit start required; stopped")
        now = self.clock.now_ms()
        if self.waiting_for_loading_gap:
            self._track_loading_gap(pattern, now)
        if self.action is not None:
            result = self.action.step(self.drive, self.clock, now, pattern, self.output)
            if result == "DONE":
                self.action = None
                if self.next_bay is not None:
                    self.bay = self.next_bay
                    self.next_bay = None
                au_exit_done = (self.stage == "SPUR_IN" and self.next_stage in
                                ("TO_BOX_EDGE", "COUNT_DOWN_ROWS") and self.pickup_commanded)
                if self.stage == "LOADING_FORWARD":
                    self.dropoff_commanded = self.pickup_commanded
                self._stage(self.next_stage, now)
                if self.stage == "DEPART":
                    self.departure_started = now
                if au_exit_done or (self.stage == "SPUR_EXIT" and self.pickup_commanded):
                    core._tilt(self.gripper, "tilt_carry")
                self._resume_forward(pattern, now)
                if self.stage == "SPUR_IN":
                    self.stage_started = self.clock.now_ms()
            elif result is not None:
                return self.stop(result)
            return None
        if self._leg_timed_out(pattern, now):
            return self.stop(self.stage + " stage timed out; stopped")
        fl, fr, left, right = pattern
        if self.stage == "AU1_LOCK":
            if self.clock.diff_ms(now, self.stage_started) < AU1_LOCK_MS:
                self.start_clear_samples = (self.start_clear_samples + 1
                                            if (fl or fr) and not (left or right) else 0)
                return self._follow(pattern, now)
            clear_before_unlock = self.start_clear_samples >= core.SIDE_CONFIRMATIONS
            self._stage("COUNT_FIRST", now)
            self.branch.armed = clear_before_unlock
        if self.stage in ("BOX_DEPART", "BOX_EXIT_CLEAR", "BOX_RETURN_CLEAR"):
            self.start_clear_samples = self.start_clear_samples + 1 if not (left or right) else 0
            if self.start_clear_samples >= core.SIDE_CONFIRMATIONS:
                target = {"BOX_DEPART": "BOX_EXIT_CROSS", "BOX_EXIT_CLEAR": "COUNT_FIRST",
                          "BOX_RETURN_CLEAR": "TO_RAMP_BASE"}[self.stage]
                self._stage(target, now)
                # The just-observed clearance already supplies the rearm evidence.
                self.crossing.armed = True
                self.branch.armed = True
        elif self.stage in ("BOX_EXIT_CROSS", "TO_BOX_EDGE", "TO_RAMP_BASE"):
            if self.box_edge_after_count and self.clock.diff_ms(now, self.stage_started) < BOX_EDGE_IGNORE_AFTER_ROW_MS:
                if left or right:
                    self.crossing.armed = False  # A line starting inside the window has to clear.
                self.crossing.observe(pattern)  # Stable clearance can arm the next fresh crossing.
                return self._follow(pattern, now)
            crossed = (self._observe_start_sides(pattern) if self.stage == "BOX_EXIT_CROSS"
                       else self.crossing.observe(pattern))
            if crossed:
                if self.stage == "BOX_EXIT_CROSS":
                    self.output("Box exit edge ignored: clear it before counting upper row 1")
                    self._stage("BOX_EXIT_CLEAR", now)
                elif self.stage == "TO_BOX_EDGE":
                    self.output("Return box edge: continue inside the box; do not turn here")
                    self._stage("BOX_RETURN_CLEAR", now)
                else:
                    self.output("Home base cross reached: pivot " + self.outer_inward + " to outer aisle")
                    self._begin(self._pivot(self.outer_inward, now), "TO_OUTER_CORNER")
                    return None
        elif self.stage == "DEPART":
            if not self.start_cross_seen:
                self._observe_start_sides(pattern)
            else:
                self.start_clear_samples = self.start_clear_samples + 1 if not (left or right) else 0
                if self.start_clear_samples >= core.MARKER_CONFIRMATIONS:
                    self._stage("TO_FIRST_CORNER", now)
        elif self.stage in ("TO_FIRST_CORNER", "TO_OUTER_CORNER", "TO_HOME_CORNER"):
            side = self.home_corner if self.stage == "TO_HOME_CORNER" else self.outer_inward
            seen = left and not right if side == "LEFT" else right and not left
            if (self.stage == "TO_FIRST_CORNER" and self.clock.diff_ms(now, self.departure_started)
                    < core.START_SIDE_IGNORE_MS):
                seen = False
            self.corner_samples = self.corner_samples + 1 if not (fl or fr) and seen else 0
            if self.corner_samples >= core.SIDE_CONFIRMATIONS:
                target = {"TO_FIRST_CORNER": "COUNT_FIRST", "TO_OUTER_CORNER": "COUNT_OUTER_LOADING",
                          "TO_HOME_CORNER": "TO_FINISH"}[self.stage]
                self.output("Corner: pivoting " + side)
                self._begin(self._pivot(side, now), target)
                return None
        elif self.stage in ("COUNT_FIRST", "COUNT_NEXT", "COUNT_LOADING", "COUNT_DOWN_ROWS",
                            "COUNT_OUTER_LOADING"):
            if self.stage in ("COUNT_FIRST", "COUNT_NEXT"):
                side = self.spur_side
                target = self.first_bay_branches if self.stage == "COUNT_FIRST" else 1
                next_stage = "SPUR_IN"
            elif self.stage == "COUNT_DOWN_ROWS":
                side, target, next_stage = opposite(self.spur_side), self.bay - 1, "TO_BOX_EDGE"
            elif self.stage == "COUNT_LOADING":
                if self.waiting_for_loading_gap:
                    return self._follow(pattern, now)
                side = self.unload_side
                target = self._loading_branch_target()
                next_stage = "LOADING_FORWARD"
            else:
                side = self.outer_inward
                target = field_map.first_branch(self.outer_aisle, self.destination)
                next_stage = "LOADING_FORWARD"
            if self.branch.observe(pattern, side):
                self.output("%s branch %d/%d | %s" % (side, self.branch.count, target, self.stage))
                if self.branch.count == target:
                    if next_stage == "TO_BOX_EDGE":
                        self.output("Upper row 1 passed: ignore box crossings for %d ms" % BOX_EDGE_IGNORE_AFTER_ROW_MS)
                        self._stage("TO_BOX_EDGE", now)
                    else:
                        name = self.slots[self.bay - 1] if next_stage == "SPUR_IN" else self.destination
                        self.output("Pivoting %s into %s" % (side, name))
                        self._begin(self._pivot(side, now, bay=next_stage == "SPUR_IN"), next_stage)
                        return None
        elif self.stage == "SPUR_IN":
            ended = self._observe_spur_end(pattern, now)
            if ended is not None:
                if ended:
                    return self._at_spur_end(now)
                return None
        elif self.stage == "SPUR_EXIT":
            if self._observe_spur_exit(pattern, now):
                if self.pickup_commanded or self.bay == 6:
                    side = opposite(self.spur_side)
                    next_stage = ("COUNT_DOWN_ROWS" if self.bay > 1 else "TO_BOX_EDGE") if self.upper else "COUNT_LOADING"
                    if self.destination in self.loading_branches_after_gap:
                        self.loading_clear_since = None
                        self.waiting_for_loading_gap = True
                    self.output("%s exit: %s towards %s" % (self.slots[self.bay - 1], side, self.destination))
                else:
                    side, next_stage = self.spur_side, "COUNT_NEXT"
                    self.bay += 1
                    self.output("Rack exit: %s towards %s" % (side, self.slots[self.bay - 1]))
                self._begin(self._pivot(side, now), next_stage)
                return None
        elif self.stage == "LOADING_FORWARD":
            if self.clock.diff_ms(now, self.stage_started) < core.DROPOFF_FORWARD_MS:
                self.drive.write(core.FOLLOW_DUTY, core.RIGHT_FOLLOW_DUTY)
                return None
            if self.destination == "Loading 4" and self.pickup_commanded:
                if self.loading_backoff_started is None:
                    self.loading_backoff_started = now
                    self.output("Loading 4: backing up for %d ms before release" % LOADING_4_BACKOFF_MS)
                if self.clock.diff_ms(now, self.loading_backoff_started) < LOADING_4_BACKOFF_MS:
                    self.drive.write(-core.REVERSE_DUTY, -core.REVERSE_DUTY)
                    return None
            side, next_stage = self._dropoff_departure()
            factory = lambda started: lower._DropoffExit(side, started)
            action = (core._GripThenMove(self.gripper, "OPEN", factory, now)
                      if self.pickup_commanded else factory(now))
            self._begin(action, next_stage)
            return None
        elif self.stage == "TO_FINISH":
            if not self.finish_seen:
                self.finish_seen = self.finish_cross.observe(bool(left and right))
            elif pattern == ((1, 1, 1, 0) if self.rack == "A" else (1, 1, 0, 1)):
                self.finish_samples += 1
                if self.finish_samples >= core.MARKER_CONFIRMATIONS:
                    self.route_complete = True
                    return self.stop("Start area marker detected; %s route test complete; stopped" % self.profile["name"])
            else:
                self.finish_samples = 0
        return self._follow(pattern, now)

def run_route(controller_factory, pins, drive, clock, gripper, output=print,
              trace_interval_ms=0, **options):
    controller = controller_factory(drive, clock, gripper, output, **options)
    try:
        result = controller.start(tuple(pin.value() for pin in pins))
        output("Competition route | " + COMMON_REVISION + " | " + controller.profile["name"] + " | FL/FR/SL/SR")
        previous = None
        logged_at = clock.now_ms()
        while result is None:
            pattern = core.read_drive_pattern(pins, drive)
            result = controller.step(pattern)
            feedback = (pattern, controller.stage,
                        controller.action.label if controller.action is not None else "FOLLOW",
                        getattr(drive, "wheel_duties", controller.reverse_drive.last))
            now = clock.now_ms()
            phase_changed = previous is None or feedback[1:3] != previous[1:3]
            sample_due = (clock.diff_ms(now, logged_at) >= trace_interval_ms
                          if trace_interval_ms else feedback != previous)
            if phase_changed or sample_due or result is not None:
                prefix = "%d ms | " % now if trace_interval_ms else ""
                output(prefix + "FL/FR/SL/SR=%s | %s | %s | Left=%+.3f Right=%+.3f" %
                       ("".join(map(str, pattern)), feedback[1], feedback[2],
                        feedback[3][0], feedback[3][1]))
                previous = feedback
                logged_at = now
            if result is None:
                clock.sleep_ms(core.POLL_MS)
        return result
    finally:
        controller.stop()
common = _BundleNamespace()
for _bundle_name in ('core', 'COMMON_REVISION', 'opposite', 'BranchCounter', 'BothSidesGate', 'AU1_LOCK_MS', 'BOX_EDGE_IGNORE_AFTER_ROW_MS', 'LOADING_4_BACKOFF_MS', 'UPPER_PICKUP_REVERSE_MS', 'AU_EXIT_FORWARD_MS', '_UpperAExit', 'RouteController', 'run_route'):
    if _bundle_name in globals():
        setattr(common, _bundle_name, globals()[_bundle_name])


common.lower = lower

TEST_PICKUP_BAY = 6

LEG_TIMEOUT_MS = 60000

RAMP_FOLLOW_DUTY = 0.60

PROFILE = {"name": "A upper", "rack": "A", "level": "U", "destination": "Loading 2"}

class CompetitionController(common.RouteController):
    def __init__(self, drive, clock, gripper, output=print,
                 test_pickup_bay=TEST_PICKUP_BAY, detector=None):
        profile = dict(PROFILE)
        profile.update(leg_timeout_ms=LEG_TIMEOUT_MS, ramp_duty=RAMP_FOLLOW_DUTY)
        common.RouteController.__init__(self, profile, drive, clock, gripper, output,
                                        test_pickup_bay, detector)


FULL_AL_ROUTE = True
TEST_REVISION = common.COMMON_REVISION + " | " + PROFILE["name"]
ROUTE_LABEL = "%s1%s..%s6%s -> %s -> home" % (
    PROFILE["rack"], PROFILE["level"], PROFILE["rack"], PROFILE["level"], PROFILE["destination"])

POLARITY_REVISION = "polarity-competition-v66"

HALL_GPIO = 26

HALL_THRESHOLD_V = 0.050

HALL_THRESHOLD_UPPER_V = 0.050

UPPER_SPUR_END_CONFIRMATIONS = 1

UPPER_END_ON_ONE_FRONT = False

UPPER_RIGHT_ONLY_END_MS = 3000

UPPER_SPUR_MIN_MS = 400

DESCENT_PAIR_WINDOW_SAMPLES = core.MAIN_LINE_PAIR_WINDOW_MS // core.POLL_MS

DESCENT_TURN_AT_FIRST_CROSSING = False

BOX_EDGE_COUNTS_IN_PROGRESS = True

EXIT_BOX_EDGE_BEFORE_CORNER = True

OUTER_CORNER_IGNORE_MS = 2000

CORNER_SIDE_QUIET_MS = 1500

HOME_LEG_RECOVERY_MS = 2500

FINISH_MARKER_WINDOW_MS = 2000

FINISH_LEG_MAX_MS = 10000

MAIN_STEER_KEEPS_DIFFERENCE = True

DESCENT_STAGES = ("TO_BOX_EDGE", "BOX_RETURN_CLEAR", "TO_RAMP_BASE")

UPPER_DESCENT_STEER = 0.20

UPPER_DESCENT_STEER_STAGES = ("COUNT_DOWN_ROWS",) + DESCENT_STAGES

HALL_SAMPLES = 16

HALL_VREF = 3.3

HALL_APPROACH_MS = 200

HALL_SETTLE_MS = 100

POLARITY_SIDE = {"N": "A", "S": "B"}

POLARITY_GRIPPER_OPEN_DEG = 180

POLARITY_GRIPPER_CLOSED_DEG = 201

POLARITY_TILT_CARRY_DEG = 10

POLARITY_TURN_180_TIMEOUT_MS = 12000

POLARITY_RAMP_DUTY = 0.80

RAMP_CLIMB_DUTY = 1.0

GREEN_LOST_RIGHT_BOOST = 0.10

RAMP_CLIMB_STAGES = ("AU1_LOCK", "BOX_DEPART", "BOX_EXIT_CROSS", "BOX_EXIT_CLEAR")

POLARITY_MAIN_DUTY = 1.0

MAX_SPEED_MODE = False

MAX_MODE_PIVOT_DUTY = 0.70

MAIN_LINE_STAGES = ("DEPART", "TO_FIRST_CORNER", "COUNT_FIRST", "COUNT_NEXT", "COUNT_LOADING",
                    "TO_OUTER_CORNER", "COUNT_OUTER_LOADING", "TO_HOME_CORNER", "TO_FINISH",
                    "TO_CROSS_CORNER", "TO_REENTRY_CORNER")

UPPER_PICKUP_EXIT_EXTRA_MS = 150

AU_EXIT_EXTRA_MS = 150

AU_EXIT_LINE = 2

UPPER_EXIT_SQUARE_UP = True

UPPER_EXIT_SQUARE_UP_MS = 1500

UPPER_EXIT_REVERSE_TIMEOUT_MS = 7000

BUTTON_GPIO = 22

BUTTON_DEBOUNCE_MS = 50

A_LOWER_BAY_RIGHT_BIAS = 0.10

A_UPPER_BAY_LEFT_BIAS = 0.15

BAY_ENTRY_BIAS = {"A lower": A_LOWER_BAY_RIGHT_BIAS, "B lower": 0,
                  "A upper": -A_UPPER_BAY_LEFT_BIAS, "B upper": A_LOWER_BAY_RIGHT_BIAS}

A_LOWER_BAY_LINK_EXTRA_MS = 100

ROUTE_TRACE_INTERVAL_MS = 100

ROUTE_TRACE_MAX_SAMPLES = 600

ROUTE_TRACE_MAX_EVENTS = 400

ROUTE_TRACE_KEEPALIVE_MS = 500

ROUTE_TRACE_FILE = "last_route.log"

ROUTE_TRACE_PREVIOUS = "prev_route.log"

ROUTE_TRACE_HISTORY = ("prev_route.log", "prev2_route.log", "prev3_route.log")

ROUTE_TRACE_KEEP_MIN_BYTES = 6000

TRACE_FLUSH = None

LIVE_TRACE_PRINT = False

def flush_trace():
    if TRACE_FLUSH is not None:
        try:
            TRACE_FLUSH()
        except Exception:
            pass

SIDE_LOADINGS = {"A": ("Loading 1", "Loading 2"), "B": ("Loading 3", "Loading 4")}

class HallSensor:
    """Average ADC readings; classify against the no-magnet baseline."""

    def __init__(self, adc, threshold_v=HALL_THRESHOLD_V, samples=HALL_SAMPLES):
        self.adc = adc
        self.threshold_v = threshold_v
        self.samples = samples
        self.baseline = None

    def volts(self):
        total = 0
        for _ in range(self.samples):
            total += self.adc.read_u16()
        return total * HALL_VREF / (65535 * self.samples)

    def calibrate(self):
        """Call with no box near the sensor."""
        self.baseline = self.volts()
        return self.baseline

    def classify(self, threshold_v=None):
        """Return ("N" | "S" | None, volts)."""
        if self.baseline is None:
            raise ValueError("Calibrate the Hall sensor before classifying")
        threshold = self.threshold_v if threshold_v is None else threshold_v
        volts = self.volts()
        change = volts - self.baseline
        if change >= threshold:
            return "N", volts
        if change <= -threshold:
            return "S", volts
        return None, volts

class _HallApproach:
    """Forward a little past the line end, read the Hall sensor, back up again."""

    def __init__(self, controller, now):
        self.controller = controller
        self.started = now
        self.phase = "FORWARD"
        self.label = "HALL APPROACH"
        self.reverse_powered = False

    def step(self, drive, clock, now, pattern, output):
        elapsed = clock.diff_ms(now, self.started)
        if self.phase == "FORWARD":
            if elapsed < HALL_APPROACH_MS:
                drive.write(core.FOLLOW_DUTY, core.RIGHT_FOLLOW_DUTY)
                return None
            self.phase, self.started, self.label = "SETTLE", now, "HALL READ"
            drive.stop()
            return None
        if self.phase == "SETTLE":
            drive.stop()
            if elapsed < HALL_SETTLE_MS:
                return None
            self.controller.hall_reading = self.controller.hall.classify(
                threshold_v=self.controller.hall_threshold())
            polarity, volts = self.controller.hall_reading
            self.controller._hall_status("read %.3f V: %s" % (volts, polarity or "no magnet"))
            self.phase, self.started, self.label = "BACK", now, "HALL BACK"
            return None
        if elapsed < HALL_APPROACH_MS:
            drive.write(-core.REVERSE_DUTY, -core.REVERSE_DUTY)
            self.reverse_powered = True
            return None
        # Hand over to the original bay-end decision (pick up or next bay).
        self.controller.action = None
        return self.controller._decide_spur_end(now, self.reverse_powered)

class _LoadedUpperPivot(core._Pivot):
    """Advance and pause, then spin for a fixed time before resuming forward drive."""

    SPIN_MS = 1650

    def __init__(self, now):
        core._Pivot.__init__(self, "LEFT", now, axle_ms=common.AU_EXIT_FORWARD_MS)
        self.spin_started = None

    def step(self, drive, clock, now, pattern, output):
        if self.spin_started is None:
            if clock.diff_ms(now, self.started) < self.axle_ms + core.PIVOT_STOP_MS:
                return core._Pivot.step(self, drive, clock, now, pattern, output)
            self.spin_started = now  # First tick that actually commands the wheels to spin.
        elapsed = clock.diff_ms(now, self.spin_started)
        if elapsed < self.SPIN_MS:
            self._spin(drive)
            return None
        output("Upper loaded turn: timed spin complete, forward at %d ms" % elapsed)
        return "DONE"

class _UpperExit(common._UpperAExit):
    """Square up on the centre line and advance before the return pivot; B mirrors A."""

    def __init__(self, now, loaded=True, mirrored_right_boost=0):
        common._UpperAExit.__init__(self, now)
        self.loaded = loaded
        self.mirrored_right_boost = mirrored_right_boost
        self.left_samples = 0
        self.right_samples = 0
        self.left_done = False
        self.right_done = False
        self.first_side_at = None

    def step(self, drive, clock, now, pattern, output):
        if UPPER_EXIT_SQUARE_UP and self.samples < core.MARKER_CONFIRMATIONS:
            if self.first_side_at is None and (
                    clock.diff_ms(now, self.started) >= UPPER_EXIT_REVERSE_TIMEOUT_MS):
                return "A upper reverse timed out before main-line confirmation; stopped"
            if (self.first_side_at is not None
                    and clock.diff_ms(now, self.first_side_at) >= UPPER_EXIT_SQUARE_UP_MS):
                drive.stop()
                self.samples = core.MARKER_CONFIRMATIONS
                output("Upper exit: one side on the centre line; square-up time up, turning")
                return None
            left, right = pattern[2], pattern[3]
            self.left_samples = self.left_samples + 1 if left else 0
            self.right_samples = self.right_samples + 1 if right else 0
            self.left_done = self.left_done or self.left_samples >= core.MARKER_CONFIRMATIONS
            self.right_done = self.right_done or self.right_samples >= core.MARKER_CONFIRMATIONS
            if self.first_side_at is None and (self.left_done or self.right_done):
                self.first_side_at = now
            if self.left_done and self.right_done:
                drive.stop()
                self.samples = core.MARKER_CONFIRMATIONS  # Squared up: advance and pivot next.
                output("Upper exit: both side sensors on the centre line")
            elif self.mirrored_right_boost:
                # B mirrors this action: its logical left wheel is the vehicle's right wheel.
                base = core.REVERSE_DUTY if self.left_done or self.right_done else core.STRAIGHT_REVERSE_DUTY
                core.write_reverse_duties(drive, 0 if self.left_done else -min(1, base + self.mirrored_right_boost),
                                          0 if self.right_done else -base)
            else:
                drive.write(0 if self.left_done else -core.REVERSE_DUTY,
                            0 if self.right_done else -core.REVERSE_DUTY)
            return None
        if self.pivot is None and self.samples >= core.MARKER_CONFIRMATIONS:
            if self.loaded:
                self.pivot = _LoadedUpperPivot(now)
            else:
                self.pivot = core._Pivot("LEFT", now, axle_ms=common.AU_EXIT_FORWARD_MS,
                                         line_number=AU_EXIT_LINE,
                                         merge_ms=core.TURN_180_MERGE_MS,
                                         timeout_ms=core.TURN_180_TIMEOUT_MS)
        return common._UpperAExit.step(self, drive, clock, now, pattern, output)

class _PairCrossingGate:
    """A fresh crossing: both sides clear, then each side lit within the window."""

    def __init__(self, window=None):
        self.window = DESCENT_PAIR_WINDOW_SAMPLES if window is None else window
        self.armed = False
        self.clear = 0
        self.tick = 0
        self.left_at = None
        self.right_at = None

    def observe(self, pattern):
        self.tick += 1
        left, right = pattern[2:]
        if not (left or right):
            self.clear = min(self.clear + 1, core.SIDE_CONFIRMATIONS)
            if self.clear == core.SIDE_CONFIRMATIONS:
                self.armed = True
                self.left_at = self.right_at = None
            return False
        self.clear = 0
        if not self.armed:
            return False
        if left:
            self.left_at = self.tick
        if right:
            self.right_at = self.tick
        if (self.left_at is not None and self.right_at is not None
                and abs(self.left_at - self.right_at) <= self.window):
            self.armed = False
            self.left_at = self.right_at = None
            return True
        return False

class _RecordingDrive:
    """Pass commands through and remember the latest wheel commands and pivot."""

    def __init__(self, drive):
        self.drive = drive
        self.last = (0, 0)
        self.last_pivot = None

    def write(self, left, right):
        self.drive.write(left, right)
        self.last = (left, right)
        if left * right < 0:
            self.last_pivot = (left, right)

    def write_reverse_duties(self, left, right):
        core.write_reverse_duties(self.drive, left, right)
        self.last = (left, right)

    def stop(self):
        self.drive.stop()
        self.last = (0, 0)

    def __getattr__(self, name):
        return getattr(self.drive, name)

class _BiasDrive:
    """Add +bias/2 to the left wheel and -bias/2 to the right, clamped to -1..1."""

    def __init__(self, drive, bias):
        self.drive = drive
        self.half = bias / 2

    def write(self, left, right):
        self.drive.write(max(-1, min(1, left + self.half)), max(-1, min(1, right - self.half)))

    def stop(self):
        self.drive.stop()

    def __getattr__(self, name):
        return getattr(self.drive, name)

class _KeepDifferenceDrive:
    """Clamp to 1.0 by lowering both wheels together, so left minus right is unchanged."""

    def __init__(self, drive, bias=0):
        self.drive = drive
        self.half_bias = bias / 2

    def write(self, left, right):
        left += self.half_bias
        right -= self.half_bias
        excess = max(left, right, 1.0) - 1.0
        self.drive.write(max(-1, left - excess), max(-1, right - excess))

    def stop(self):
        self.drive.stop()

    def __getattr__(self, name):
        return getattr(self.drive, name)

class _ExtraTurn:
    """Run an action ending in a pivot, then keep pivoting the same way for extra_ms."""

    def __init__(self, action, extra_ms):
        self.action = action
        self.extra_ms = extra_ms
        self.done_at = None
        self.recorder = None

    @property
    def label(self):
        return self.action.label + (" EXTRA" if self.done_at is not None else "")

    def step(self, drive, clock, now, pattern, output):
        if self.recorder is None or self.recorder.drive is not drive:
            self.recorder = _RecordingDrive(drive)
        if self.done_at is None:
            result = self.action.step(self.recorder, clock, now, pattern, output)
            if result != "DONE" or self.extra_ms <= 0 or self.recorder.last_pivot is None:
                return result
            self.done_at = now
        if clock.diff_ms(now, self.done_at) >= self.extra_ms:
            return "DONE"
        drive.write(*self.recorder.last_pivot)
        return None

def _side_geometry(side):
    """Aisle attributes the existing controller uses after pickup."""
    inward = "RIGHT" if side == "A" else "LEFT"
    return {"rack": side, "outer_aisle": "LEFT_LOWER" if side == "A" else "RIGHT_LOWER",
            "outer_inward": inward, "home_corner": common.opposite(inward)}

class PolarityMixin:
    """Choose pickup bay and delivery side from the Hall sensor."""

    def _polarity_init(self, hall, free):
        self.hall = hall
        self.free = free
        self.polarity = None
        self.delivery_side = None
        self.green_ramp_departure = False
        self.green_loss_started = None
        self.b_upper_exit_departure = False
        self.baseline_left_search_ms = None
        self.cross = False
        self.hall_reading = None
        self.delivered = False

    def _set_side(self, side):
        for name, value in _side_geometry(side).items():
            setattr(self, name, value)

    def _begin(self, action, next_stage):
        if self.upper and self.stage == "TO_RAMP_BASE" and next_stage == "TO_OUTER_CORNER":
            action.axle_ms = 500  # Advance onto the box baseline before either delivery turn.
        elif (self.upper and self.stage == "SPUR_EXIT" and self.pickup_commanded
                and next_stage in ("COUNT_DOWN_ROWS", "TO_BOX_EDGE")):
            action = _ExtraTurn(action, UPPER_PICKUP_EXIT_EXTRA_MS)
        elif (self.upper and self.profile["rack"] == "B" and self.stage == "SPUR_IN"
              and self.pickup_commanded and next_stage == "SPUR_EXIT"):
            # B upper mirrors A upper after a pickup: grip, reverse to the centre line,
            # advance, then confirm the timed pivot (RIGHT via the mirror).
            node = action
            while node is not None and not hasattr(node, "motion_factory"):
                node = getattr(node, "action", None) or getattr(node, "then", None)
            if node is not None:
                node.motion_factory = lambda started: _UpperExit(started, mirrored_right_boost=0.10)
                next_stage = "COUNT_DOWN_ROWS" if self.bay > 1 else "TO_BOX_EDGE"
        elif (self.upper and self.profile["rack"] == "A" and self.stage == "SPUR_IN"
              and self.pickup_commanded and next_stage in ("COUNT_DOWN_ROWS", "TO_BOX_EDGE")):
            # A-upper exit: grip, reverse to the centre line, advance, pivot LEFT.
            grip = getattr(action, "then", action)  # Unwrap a forward approach.
            if getattr(grip, "motion_factory", None) is common._UpperAExit:
                grip.motion_factory = _UpperExit
        common.RouteController._begin(self, action, next_stage)

    def _bay_link(self, side, now):
        action = common.RouteController._bay_link(self, side, now)
        if self.profile["name"] in ("A lower", "B upper") and A_LOWER_BAY_LINK_EXTRA_MS:
            link = getattr(action, "link", action)  # Unwrap a trim wrapper if present.
            if not isinstance(link, core._BayLink):
                link = action
            link.forward_ms += A_LOWER_BAY_LINK_EXTRA_MS
            if link.forward_ms >= core.BAY_LINK_FORWARD_TIMEOUT_MS:
                raise ValueError("%s bay-link advance exceeds its timeout" % self.profile["name"])
            self.output("%s: bay-link advance %d ms" % (self.profile["name"], link.forward_ms))
        return action

    def _hall_status(self, status):
        self.output("Hall bay %s | baseline %.3f V | %s" % (
            self.slots[self.bay - 1], self.hall.baseline, status))

    def _decide_spur_end(self, now, reversing):
        result = common.RouteController._at_spur_end(self, now, reversing)
        if (self.upper and self.bay == 6 and not self.pickup_commanded
                and self.next_stage == "SPUR_EXIT" and self.terminal is None):
            # Empty upper rack: the lower-rack 180 turn counts the wrong lines on the
            # upper crossroads and spun 360 (26 Nov). Use the upper reverse-to-centre-
            # line exit instead (mirrored for B), with the extra turn.
            exit_action = self._reflect(_UpperExit(now, loaded=False), self.spur_side == "RIGHT")
            self.action = _ExtraTurn(exit_action, AU_EXIT_EXTRA_MS)
            self.next_stage = "COUNT_DOWN_ROWS"
            self.drive.stop()
            self.output("Empty upper rack: reverse to the centre line, then turn to the ramp")
        return result

    def _observe_spur_end(self, pattern, now):
        if self.upper and UPPER_RIGHT_ONLY_END_MS:
            if tuple(pattern[:2]) == ((0, 1) if self.profile["rack"] == "A" else (1, 0)):
                if getattr(self, "right_only_since", None) is None:
                    self.right_only_since = now
                elif self.clock.diff_ms(now, self.right_only_since) >= UPPER_RIGHT_ONLY_END_MS:
                    self.right_only_since = None
                    self.output("Upper bay: front-%s only for %d ms; treating as the bay end" % (
                        "right" if self.profile["rack"] == "A" else "left", UPPER_RIGHT_ONLY_END_MS))
                    self.drive.stop()
                    return True
            else:
                self.right_only_since = None
        if (self.upper and not (pattern[0] or pattern[1]) and not self.spur_end_armed
                and self.spur_pair_seen and self.spur_visible_ms >= UPPER_SPUR_MIN_MS):
            self.spur_end_armed = True  # Short upper bay line: enough on-line travel.
        result = common.RouteController._observe_spur_end(self, pattern, now)
        if (self.upper and UPPER_END_ON_ONE_FRONT and result is None
                and self.spur_end_armed and not (pattern[0] and pattern[1])):
            self.drive.stop()
            return True
        if (self.upper and result is False
                and self.end_samples >= UPPER_SPUR_END_CONFIRMATIONS):
            return True
        return result

    def _reset(self, now):
        common.RouteController._reset(self, now)
        if self.upper:
            self.crossing = _PairCrossingGate()

    def hall_threshold(self):
        if self.upper:
            return HALL_THRESHOLD_UPPER_V
        return self.profile.get("hall_threshold_v", HALL_THRESHOLD_V)

    def _at_spur_end(self, now):
        self._hall_status("triggered; awaiting reading")
        self.hall_reading = None
        self._begin(_HallApproach(self, now), self.stage)
        return None

    def _detect(self, name):
        polarity, volts = self.hall_reading or self.hall.classify(threshold_v=self.hall_threshold())
        self.output("%s Hall %.3f V (baseline %.3f V): %s" % (
            name, volts, self.hall.baseline,
            {"N": "NORTH", "S": "SOUTH"}.get(polarity, "no magnet")))
        if polarity is None:
            return False
        side = POLARITY_SIDE[polarity]
        if not self.free[side]:
            side = "B" if side == "A" else "A"
        free = self.free[side]
        if not free:
            self.output("All loading areas occupied; leaving this box")
            return False
        # Prefer this rack's usual (tested) loading area if it is on that side and free.
        destination = self.profile["destination"] if self.profile["destination"] in free else free[0]
        self.polarity = polarity
        self.delivery_side = side
        self.destination = destination
        if self.upper:
            self._set_side(side)
        elif side != self.rack:
            self.cross = True
        self.output("Pick %s at %s -> %s%s" % (
            {"N": "NORTH", "S": "SOUTH"}[polarity], name, destination,
            " (cross to the other side via home)" if self.cross else ""))
        return True

    def _stage(self, stage, now):
        # Search time is tracked only along the baseline after turning towards the B aisle.
        self.baseline_left_search_ms = (0 if self.upper and self.stage == "TO_RAMP_BASE"
                                        and stage == "TO_OUTER_CORNER" and self.outer_inward == "LEFT" else None)
        self.b_upper_exit_departure = (self.stage == "SPUR_IN" and self.profile["name"] == "B upper"
                                       and self.pickup_commanded and stage in ("COUNT_DOWN_ROWS", "TO_BOX_EDGE"))
        if stage == "TO_BOX_EDGE" and DESCENT_TURN_AT_FIRST_CROSSING:
            stage = "TO_RAMP_BASE"  # Turn at the first crossing on the way down.
        if stage == "SPUR_IN" and self.hall is not None:
            self._hall_status("entered; awaiting line end")
        if stage == "COUNT_LOADING":
            if self.cross:
                stage = "TO_CROSS_CORNER"
            elif self.pickup_commanded and self._loading_branch_count() == 0:
                stage = "TO_REENTRY_CORNER"
        if self.stage == "LOADING_FORWARD" and self.delivery_side is not None:
            self.free[self.delivery_side].remove(self.destination)
            self.delivered = True
            self.output("Dropoff sequence complete at " + self.destination)
        common.RouteController._stage(self, stage, now)
        self.side_run_active = False
        self.last_side_end = now  # Each stage starts quiet: nothing counts as a recent side line.
        self.quiet_before_run = 0
        if stage == "TO_OUTER_CORNER":
            self.box_exit_seen = not (self.upper and EXIT_BOX_EDGE_BEFORE_CORNER)
            self.box_exit_gate = _PairCrossingGate()
        if stage == "TO_FINISH":
            self.marker_samples = 0
            self.marker_seen_at = None
        if self.upper and stage == "TO_BOX_EDGE" and BOX_EDGE_COUNTS_IN_PROGRESS and not self.box_edge_after_count:
            self.crossing.armed = True  # Side sensors on now = the box edge.

    def _leg_timed_out(self, pattern, now):
        if self.baseline_left_search_ms is None:
            return common.RouteController._leg_timed_out(self, pattern, now)
        # A blind interval has its own 30 s limit. Keep the normal limit for on-line travel.
        elapsed = self.clock.diff_ms(now, self.stage_started) - self.baseline_left_search_ms
        return (pattern[0] or pattern[1]) and elapsed >= self.profile["leg_timeout_ms"]

    def _search_b_baseline(self, now):
        if self.lost_since is None:
            self.lost_since = now
            self.output("B baseline after left turn: fronts dark, forward with +10 points on right")
        if self.clock.diff_ms(now, self.lost_since) >= 30000:
            return self.stop("B baseline after left turn: front line missing for 30 s; stopped")
        self.steer = 0
        self.drive.write(core.FOLLOW_DUTY, min(1.0, core.RIGHT_FOLLOW_DUTY + 0.10))
        return None

    def _resume_forward(self, pattern, now):
        if self.baseline_left_search_ms is not None and not (pattern[0] or pattern[1]):
            return self._search_b_baseline(now)
        if self.b_upper_exit_departure and not (pattern[0] or pattern[1]):
            if self.lost_since is None:
                self.lost_since = now
                self.output("B upper loaded exit: searching forward with +5 points on left")
                # Discard partial side markers from before the gap.
                self.branch.high_samples = self.branch.clear_samples = 0
                self.crossing.left_at = self.crossing.right_at = None
            if self.clock.diff_ms(now, self.lost_since) > 30000:
                return self.stop("B upper loaded exit: line lost for over 30 s; stopped")
            self.steer = 0
            self.drive.write(min(1.0, core.FOLLOW_DUTY + 0.05), core.RIGHT_FOLLOW_DUTY)
            return None
        return common.RouteController._resume_forward(self, pattern, now)

    def _follow(self, pattern, now):
        if self.baseline_left_search_ms is not None and not (pattern[0] or pattern[1]):
            return self._search_b_baseline(now)
        stage = self.stage
        if self.green_ramp_departure and (stage in RAMP_CLIMB_STAGES or stage == "COUNT_FIRST"):
            if not (pattern[0] or pattern[1]):
                if self.green_loss_started is None:
                    self.green_loss_started = now
                    self.output("Green departure: fronts dark, forward with +%d points on right"
                                % round(100 * GREEN_LOST_RIGHT_BOOST))
                if self.clock.diff_ms(now, self.green_loss_started) >= core.LINE_LOST_LIMIT_MS:
                    return self.stop("Green departure: front line not recovered; stopped")
                self.steer = 0
                self.drive.write(core.FOLLOW_DUTY, min(1.0, core.RIGHT_FOLLOW_DUTY + GREEN_LOST_RIGHT_BOOST))
                return None
            if self.green_loss_started is not None:
                self.output("Green departure: front line recovered, resuming line following")
                self.green_loss_started = None

        main_duty = (stage in MAIN_LINE_STAGES and POLARITY_MAIN_DUTY
                     and not (self.upper and stage in RAMP_CLIMB_STAGES + ("COUNT_FIRST",)))
        # Bay-entry trim is already applied in _follow_steered.
        bias = (A_LOWER_BAY_RIGHT_BIAS if self.profile["name"] == "B upper" and stage != "SPUR_IN"
                and (pattern[0] or pattern[1]) else 0)
        if not (main_duty or bias):
            return self._follow_inner(pattern, now)
        drive, duty = self.drive, core.MAIN_FOLLOW_DUTY
        self.drive = (_KeepDifferenceDrive(drive, bias) if MAIN_STEER_KEEPS_DIFFERENCE or bias
                      else _BiasDrive(drive, 0))
        if main_duty:
            core.MAIN_FOLLOW_DUTY = POLARITY_MAIN_DUTY
        try:
            return self._follow_inner(pattern, now)
        finally:
            self.drive, core.MAIN_FOLLOW_DUTY = drive, duty

    def _follow_inner(self, pattern, now):
        stage = self.stage
        if (stage == "TO_HOME_CORNER" and HOME_LEG_RECOVERY_MS and not (pattern[0] or pattern[1])
                and self.last_front_side
                and self.clock.diff_ms(now, self.stage_started) < HOME_LEG_RECOVERY_MS):
            if self.lost_since is None:
                self.lost_since = now
            self.output("Home leg: line lost, recovering towards the %s" % self.last_front_side.lower()) \
                if self.lost_since == now else None
            self._recover_line()
            return None
        if self.upper and stage in DESCENT_STAGES and not (pattern[0] or pattern[1]):
            self.last_front_side = None  # No recovery pivot: drive on to the baseline.
        if self.upper and stage in UPPER_DESCENT_STEER_STAGES and UPPER_DESCENT_STEER:
            drive, steer = self.drive, core.ONE_SIDE_STEER
            self.drive = _BiasDrive(drive, 0)  # Caps each wheel at 1.0.
            core.ONE_SIDE_STEER = UPPER_DESCENT_STEER
            try:
                return self._follow_steered(pattern, now)
            finally:
                self.drive, core.ONE_SIDE_STEER = drive, steer
        return self._follow_steered(pattern, now)

    def _follow_steered(self, pattern, now):
        stage = self.stage
        if self.upper and stage in RAMP_CLIMB_STAGES and RAMP_CLIMB_DUTY:
            drive, duty = self.drive, self.profile["ramp_duty"]
            # At full power the outer wheel cannot go above 1.0, so clipping it halved the
            # steering (30 Nov: veered off the line right after leaving home). Keep the
            # left/right difference by slowing the inner wheel instead, as on the main line.
            self.drive = (_KeepDifferenceDrive(drive) if MAIN_STEER_KEEPS_DIFFERENCE
                          else _BiasDrive(drive, 0))
            self.profile["ramp_duty"] = RAMP_CLIMB_DUTY
            try:
                return common.RouteController._follow(self, pattern, now)
            finally:
                self.drive, self.profile["ramp_duty"] = drive, duty
        bias = BAY_ENTRY_BIAS.get(self.profile["name"], 0) if stage == "SPUR_IN" else 0
        if bias:
            # Per-rack steer into the bays (see BAY_ENTRY_BIAS).
            drive = self.drive
            self.drive = _BiasDrive(drive, bias)
            try:
                return common.RouteController._follow(self, pattern, now)
            finally:
                self.drive = drive
        if stage not in ("TO_CROSS_CORNER", "TO_REENTRY_CORNER"):
            return common.RouteController._follow(self, pattern, now)
        # Treat it exactly like the existing home-corner approach (no recovery arc).
        self.stage = "TO_HOME_CORNER"
        try:
            return common.RouteController._follow(self, pattern, now)
        finally:
            self.stage = stage

    side_run_active = False
    last_side_end = 0
    quiet_before_run = 0

    def _track_side_quiet(self, pattern, now):
        """Remember how long the side sensors were quiet before the current side run."""
        if pattern[2] or pattern[3]:
            if not self.side_run_active:
                self.side_run_active = True
                self.quiet_before_run = self.clock.diff_ms(now, self.last_side_end)
        elif self.side_run_active:
            self.side_run_active = False
            self.last_side_end = now

    def _corner_too_soon(self):
        return self.side_run_active and self.quiet_before_run < CORNER_SIDE_QUIET_MS

    marker_samples = 0
    marker_seen_at = None

    def _finish_step(self, pattern):
        """TO_FINISH: marker-then-crossing counts as home too; never cross the field for it."""
        now = self.clock.now_ms()
        if self.clock.diff_ms(now, self.stage_started) >= FINISH_LEG_MAX_MS:
            return self.stop("Home marker not found within %d ms; stopped" % FINISH_LEG_MAX_MS)
        marker = (1, 1, 1, 0) if self.rack == "A" else (1, 1, 0, 1)
        if tuple(pattern) == marker:
            self.marker_samples += 1
            if self.marker_samples >= core.MARKER_CONFIRMATIONS:
                self.marker_seen_at = now
        else:
            self.marker_samples = 0
        was_seen = self.finish_seen
        result = common.RouteController._step(self, pattern)
        if (result is None and self.finish_seen and not was_seen and self.marker_seen_at is not None
                and self.clock.diff_ms(now, self.marker_seen_at) <= FINISH_MARKER_WINDOW_MS):
            self.route_complete = True
            return self.stop("Start area marker detected; %s route test complete; stopped"
                             % self.profile["name"])
        return result

    def _step(self, pattern):
        if (self.terminal is None and len(pattern) == 4
                and all(type(v) is int and v in (0, 1) for v in pattern)):
            now = self.clock.now_ms()
            self._track_side_quiet(pattern, now)
            if self.baseline_left_search_ms is not None and self.lost_since is not None and (pattern[0] or pattern[1]):
                self.baseline_left_search_ms += self.clock.diff_ms(now, self.lost_since)
                self.lost_since = None
            if self.b_upper_exit_departure and self.action is None:
                if self.branch.count:
                    self.b_upper_exit_departure = False  # First return row confirmed.
                elif not (pattern[0] or pattern[1]):
                    return self._resume_forward(pattern, now)
                else:
                    self.lost_since = None
        if (self.stage == "TO_FINISH" and not self.finish_seen and self.action is None
                and self.terminal is None and len(pattern) == 4
                and all(type(v) is int and v in (0, 1) for v in pattern)):
            return self._finish_step(pattern)
        if (self.stage == "TO_OUTER_CORNER" and self.action is None
                and self.terminal is None and len(pattern) == 4
                and all(type(v) is int and v in (0, 1) for v in pattern)
                and (self._corner_too_soon() or (OUTER_CORNER_IGNORE_MS and self.clock.diff_ms(
                    self.clock.now_ms(), self.stage_started) < OUTER_CORNER_IGNORE_MS))):
            now = self.clock.now_ms()
            self.previous_now = now
            self.corner_samples = 0  # Side sensors do not count towards the corner yet.
            if not getattr(self, "box_exit_seen", True) and self.box_exit_gate.observe(pattern):
                # The start box edge is met inside this window: it must still be seen.
                self.box_exit_seen = True
                self.output("Start box edge crossed: now looking for the corner")
            return self._follow(pattern, now)
        if (self.stage == "TO_OUTER_CORNER" and not getattr(self, "box_exit_seen", True)
                and self.action is None and self.terminal is None and len(pattern) == 4
                and all(type(v) is int and v in (0, 1) for v in pattern)):
            # Still inside the start box: follow until the box edge has been crossed.
            now = self.clock.now_ms()
            self.previous_now = now
            if self._leg_timed_out(pattern, now):
                return self.stop("TO_OUTER_CORNER stage timed out; stopped")
            if self.box_exit_gate.observe(pattern):
                self.box_exit_seen = True
                self.corner_samples = 0
                self.output("Start box edge crossed: now looking for the corner")
            return self._follow(pattern, now)
        if (self.stage not in ("TO_CROSS_CORNER", "TO_REENTRY_CORNER") or self.action is not None
                or self.terminal is not None or len(pattern) != 4
                or any(type(v) is not int or v not in (0, 1) for v in pattern)):
            return common.RouteController._step(self, pattern)
        # Both detours start at the observed bottom corner of the current aisle.
        now = self.clock.now_ms()
        if self.clock.diff_ms(now, self.stage_started) >= self.profile["leg_timeout_ms"]:
            return self.stop(self.stage + " stage timed out; stopped")
        fl, fr, left, right = pattern
        side = self.home_corner
        seen = left and not right if side == "LEFT" else right and not left
        self.corner_samples = (self.corner_samples + 1
                               if not (fl or fr) and seen and not self._corner_too_soon() else 0)
        if self.corner_samples >= core.SIDE_CONFIRMATIONS:
            if self.stage == "TO_REENTRY_CORNER":
                # The target was passed during aisle re-entry. Turn away from
                # the bottom-line leg and reacquire the same aisle heading north.
                turn = common.opposite(side)
                self.output("Corner: turning %s around to enter %s from the start end" %
                            (turn, self.destination))
                self._begin(core._Pivot(turn, now, timeout_ms=core.TURN_180_TIMEOUT_MS),
                            "COUNT_OUTER_LOADING")
            else:
                self.output("Corner: pivoting %s along the bottom line to the other aisle" % side)
                self._set_side(self.delivery_side)
                self._begin(self._pivot(side, now), "TO_OUTER_CORNER")
            return None
        return self._follow(pattern, now)

def board_hall_sensor():
    from machine import ADC, Pin
    return HallSensor(ADC(Pin(HALL_GPIO)))

def polarity_route(base):
    class PolarityRoute(PolarityMixin, base):
        def __init__(self, drive, clock, gripper, output=print, hall=None, free=None):
            self._polarity_init(hall, free)
            base.__init__(self, drive, clock, gripper, output,
                          test_pickup_bay=None, detector=self._detect)
            if self.upper:
                if not 0 < POLARITY_RAMP_DUTY <= (1 if MAX_SPEED_MODE else 1 - core.ONE_SIDE_STEER):
                    raise ValueError("Ramp duty must leave room for steering corrections")
                self.profile["ramp_duty"] = POLARITY_RAMP_DUTY

        def _loaded_turn_contacts(self):
            if self.upper or self.profile["name"] != "A lower":
                return base._loaded_turn_contacts(self)
            return LOWER_PICKUP_TURN_CONTACTS.get(self.bay, LOWER_PICKUP_TURN_DEFAULT)
    return PolarityRoute

class _Ring:
    """Fixed-size buffer, allocated once: the oldest entry is overwritten when it is full.
    A growing list needs a new, larger, contiguous block each time it doubles, and on the
    board that failed after a few minutes (30 Nov: "memory allocation failed, allocating 4096
    bytes" at the 513th sample, which killed the run and lost the log)."""

    def __init__(self, size):
        self.buf = [None] * size
        self.size = size
        self.start = 0
        self.count = 0

    def append(self, item):
        if self.count < self.size:
            self.buf[(self.start + self.count) % self.size] = item
            self.count += 1
        else:
            self.buf[self.start] = item
            self.start = (self.start + 1) % self.size

    def clear(self):
        for index in range(self.size):
            self.buf[index] = None
        self.start = 0
        self.count = 0

    def __len__(self):
        return self.count

    def __getitem__(self, index):
        if index < 0:
            index += self.count
        if not 0 <= index < self.count:
            raise IndexError("ring index out of range")
        return self.buf[(self.start + index) % self.size]

def _merge_trace_lines(events, samples):
    """Yield events [(ms, text)] and samples [(ms, text)] in time order, events first on ties.
    A generator: the whole merged log is never held in memory at once."""
    i = j = 0
    while i < len(events) or j < len(samples):
        if j >= len(samples) or (i < len(events) and events[i][0] <= samples[j][0]):
            yield "%d ms | # %s" % events[i]
            i += 1
        else:
            yield samples[j][1]
            j += 1

def _merge_trace(events, samples):
    return list(_merge_trace_lines(events, samples))

def _keep_previous_trace():
    """Shift last -> prev -> prev2 -> prev3 (the oldest is dropped) if the last trace is long."""
    try:
        import os
        if os.stat(ROUTE_TRACE_FILE)[6] < ROUTE_TRACE_KEEP_MIN_BYTES:
            return
        names = (ROUTE_TRACE_FILE,) + ROUTE_TRACE_HISTORY
        for index in range(len(names) - 1, 0, -1):
            try:
                os.remove(names[index])
            except OSError:
                pass
            try:
                os.rename(names[index - 1], names[index])
            except OSError:
                pass
    except OSError:
        pass

def _save_route_trace(messages):
    """Write the trace (a list or a generator). Never raises: a failed save must not stop a run."""
    try:
        import gc
        gc.collect()  # Contiguous memory for the file buffer after minutes of running.
    except ImportError:
        pass
    try:
        with open(ROUTE_TRACE_FILE, "w") as stream:
            stream.write(POLARITY_REVISION + "\n")
            for message in messages:
                stream.write(message + "\n")
    except Exception as error:  # OSError, or MemoryError on the board.
        print("Route trace unavailable: " + repr(error))
        try:
            with open(ROUTE_TRACE_FILE, "a") as stream:
                stream.write("Route trace incomplete: " + repr(error) + "\n")
        except Exception:
            pass

def run_button_mission(factory, name):
    """Button start/stop: press and release GP22 to start; press again to stop."""
    from machine import Pin, PWM
    core.GRIPPER_OPEN_DEG = POLARITY_GRIPPER_OPEN_DEG
    core.GRIPPER_CLOSED_DEG = POLARITY_GRIPPER_CLOSED_DEG
    if MAX_SPEED_MODE:
        apply_max_speed()
    core.TILT_CARRY_DEG = POLARITY_TILT_CARRY_DEG
    button = Pin(BUTTON_GPIO, Pin.IN, Pin.PULL_UP)

    class ButtonStop(Exception):
        pass

    class StopClock(core.SystemClock):
        def sleep_ms(self, duration):
            if not button.value():
                raise ButtonStop()
            core.time.sleep_ms(duration)

    def wait_button_level(level):
        clock = core.SystemClock()
        held_since = None
        while True:
            now = clock.now_ms()
            if button.value() == level:
                if held_since is None:
                    held_since = now
                elif clock.diff_ms(now, held_since) >= BUTTON_DEBOUNCE_MS:
                    return
            else:
                held_since = None
            clock.sleep_ms(core.POLL_MS)

    events = _Ring(ROUTE_TRACE_MAX_EVENTS)
    samples = _Ring(ROUTE_TRACE_MAX_SAMPLES)
    hall_by_bay = {}
    counts = [0, 0]  # Events and samples seen (kept or not).
    last_sample = [None, 0]  # Text after the timestamp, and when it was kept.
    trace_clock = core.SystemClock()

    def record(message):
        try:
            record_message(message)
        except Exception:
            pass  # Logging must never stop a run (a MemoryError here killed one on 30 Nov).

    def record_message(message):
        if message.startswith("Hall bay "):
            hall_by_bay[message.split(" | ", 1)[0]] = message
            return
        if " ms | FL/FR/SL/SR=" in message[:30]:
            counts[1] += 1
            stamp, rest = message.split(" ms | ", 1)
            stamp = int(stamp)
            if rest == last_sample[0] and stamp - last_sample[1] < ROUTE_TRACE_KEEPALIVE_MS:
                return  # Nothing changed since the kept sample.
            last_sample[0], last_sample[1] = rest, stamp
            samples.append((stamp, message))
            if LIVE_TRACE_PRINT:
                print(message)
            return
        counts[0] += 1
        events.append((trace_clock.now_ms(), message))
        if LIVE_TRACE_PRINT:
            print("%d ms | # %s" % events[-1])

    def flush():
        _save_route_trace(trace_lines())

    def trace_lines():
        for hall_line in list(hall_by_bay.values()):
            yield hall_line
        for line in _merge_trace_lines(events, samples):
            yield line
        yield "Trace: %d of %d events and %d of %d samples kept" % (
            len(events), counts[0], len(samples), counts[1])

    global TRACE_FLUSH
    TRACE_FLUSH = flush
    pins = tuple(Pin(gpio, Pin.IN) for gpio in core.SENSOR_GPIOS)
    left_dir, left_pwm, unused = core.DRIVE_MOTORS[0]
    drive = core.build_drive(Pin, PWM, motor_config=(
        (left_dir, left_pwm, core.POWERED_LEFT_FORWARD_SIGN), core.DRIVE_MOTORS[1]))
    if MAX_SPEED_MODE:
        drive = _BiasDrive(drive, 0)  # Caps steering on top of full power at 1.0.
    try:
        gripper = core.ServoGripper(Pin, PWM, core.GRIPPER_OPEN_DEG, core.GRIPPER_CLOSED_DEG,
                                   tilt_gpio=core.TILT_GPIO)
        while True:
            print(name + ": face the ramp at 1111, then press and release GP22")
            wait_button_level(1)
            wait_button_level(0)
            wait_button_level(1)
            if tuple(pin.value() for pin in pins) != (1, 1, 1, 1):
                print("Not started: face the ramp with all four sensors HIGH")
                continue
            _keep_previous_trace()  # Once per run: shift the long previous logs along.
            events.clear()
            samples.clear()
            hall_by_bay.clear()
            counts[0] = counts[1] = 0
            last_sample[0], last_sample[1] = None, 0
            try:
                clock = StopClock()
                if not button.value():
                    raise ButtonStop()
                core.open_gripper_before_route(gripper, drive, clock, output=record)
                result = common.run_route(factory, pins, drive, clock, gripper,
                                          output=record, trace_interval_ms=ROUTE_TRACE_INTERVAL_MS)
                record(result)
            except ButtonStop:
                result = "Stopped by button"
                record(result)
            except BaseException as error:
                record("Run interrupted: " + str(error))
                raise
            finally:
                drive.stop()
                _save_route_trace(trace_lines())
            print(result)
    except KeyboardInterrupt:
        print("Stopped")
    finally:
        drive.stop()
        TRACE_FLUSH = None


START_PATTERN = (1, 1, 1, 1)


class UpperAHallTest(polarity_route(CompetitionController)):
    def __init__(self, drive, clock, gripper, output=print, hall=None, free=None):
        if hall is None:
            hall = board_hall_sensor()
        if free is None:
            free = {side: list(names) for side, names in SIDE_LOADINGS.items()}
        super().__init__(drive, clock, gripper, output, hall=hall, free=free)
        gripper.open_deg = POLARITY_GRIPPER_OPEN_DEG
        core.TURN_180_TIMEOUT_MS = POLARITY_TURN_180_TIMEOUT_MS

    def start(self, pattern):
        if tuple(pattern) != START_PATTERN:
            return self.stop("A upper needs the ramp-facing 1111 start; stopped")
        baseline = self.hall.calibrate()
        self.output("Hall baseline %.3f V (keep boxes away from the sensor at start)" % baseline)
        return self.start_from_ramp(pattern)


ENTRY_CONTROLLER = UpperAHallTest


def run_route(pins, drive, clock, gripper, output=print, **options):
    return common.run_route(ENTRY_CONTROLLER, pins, drive, clock, gripper, output, **options)


def board_main():
    run_button_mission(ENTRY_CONTROLLER, "A upper Hall full test")


if __name__ == "__main__":
    board_main()
