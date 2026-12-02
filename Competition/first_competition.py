"""Shared vehicle-tuned actions and the four-round first Competition entry.

The action and original route definitions below are retained for reuse. The
board entry at the end runs the four-round Hall-sorting mission.

Preserved reference route, with every turn a pivot in place:
start box -> pivot left at the first corner -> count left branches, pivot left into
loading bay LOADING_BAY -> drive to the line end -> back up LOADING_REVERSE_MS, pivot
180 degrees -> follow the bay line back, pivot right at the main line -> count right branches, pivot right into dropoff bay DROPOFF_BAY -> forward
DROPOFF_FORWARD_MS -> reverse to the main line, pivot left -> pivot right at the
home corner -> stop at the start box marker.

The side sensors sit SIDE_SENSOR_TO_AXLE_CM ahead of the wheel axle, so each pivot
first drives forward AXLE_ALIGN_MS to bring the axle (the pivot point) onto the line.
"""

# Front-left, front-right, side-left, side-right.
SENSOR_GPIOS = (20, 19, 21, 18)
# Left motor forward sign observed on the assembled vehicle.
POWERED_LEFT_FORWARD_SIGN = 1
FORWARD_DUTY_BOOST = 0.01
STRAIGHT_REVERSE_DUTY = 0.61
PHYSICAL_PIVOT_DUTY = 0.60
POWERED_ROUTE_REVISION = "gripper-route-1123-v1"

# Legacy single-route settings for the retained run_slow_line() reference only.
# The four Competition controllers use their own route profiles and test pickups.
# Loading bays are numbered 1-6 from the dropoff end of the main line.
LOADING_BAY = 3
# Dropoff bay 1 is the green bay nearer the start corner, 2 the one nearer the loading bays.
DROPOFF_BAY = 2

FOLLOW_DUTY = 0.60
RIGHT_FOLLOW_DUTY = 0.60
# Faster line following on the main line only (23 Nov). Pivots, the axle drive, the
# corner search, the loading bay line and the dropoff manoeuvres stay at FOLLOW_DUTY.
MAIN_FOLLOW_DUTY = 0.85
MAIN_LINE_STAGES = ("TO_FIRST_CORNER", "COUNT_PICKUP", "COUNT_DROPOFF", "TO_HOME_CORNER",
                    "TO_FINISH")
# Steering: with only one front sensor on the line, ramp firmly toward it by
# STEER_RAMP per reading up to ONE_SIDE_STEER. With both on, fade the correction by
# STEER_STEP per reading so the robot carries past the line edge toward the centre.
ONE_SIDE_STEER = 0.12
# On the loading bay line, steer harder: 23 Nov gripper run 3 rode the line edge after
# the bay pivot and slid off before reaching the box.
BAY_ONE_SIDE_STEER = 0.20
# Keep turning this long after the bay pivot finds the bay line (it stopped short of 90).
BAY_PIVOT_EXTRA_MS = 100
STEER_RAMP = 0.04
STEER_STEP = 0.03
POLL_MS = 10
START_SIDE_IGNORE_MS = 3000
SIDE_CONFIRMATIONS = 5
MARKER_CONFIRMATIONS = 3
LINE_LOST_LIMIT_MS = 5000
# Away from the corners, if both fronts lose the line, arc back toward the side the line
# was last seen on by slowing that side's wheel to this duty.
RECOVER_INNER_DUTY = 0.25
# Before each pivot, drive forward so the axle reaches the line the side sensors saw.
SIDE_SENSOR_TO_AXLE_CM = 8
# Placeholder until measured: straight-line speed at FOLLOW_DUTY.
FOLLOW_SPEED_CM_PER_S = 20
AXLE_ALIGN_MS = int(1000 * SIDE_SENSOR_TO_AXLE_CM / FOLLOW_SPEED_CM_PER_S)
# Pivots: pause, then spin in place until both front sensors are on a line. The leading
# front sensor lights first; stopping there left the robot on the line edge and it lost
# the line (17 Nov run 2). The fronts must first leave any line they start on, and
# readings before PIVOT_MIN_MS are ignored as noise (a 90-degree pivot takes ~0.5 s).
PIVOT_DUTY = 0.55
PIVOT_STOP_MS = 150
PIVOT_MIN_MS = 300
PIVOT_CONFIRMATIONS = 1
TURN_FRONT_PAIR_CONFIRMATIONS = 2
# A fast sweep can pass the both-fronts moment between readings, so each front sensor
# lighting within this window of the other also counts as both on the line.
PIVOT_PAIR_WINDOW_MS = 100
# Both fronts dark this long ends a line contact (and leaving the starting line).
PIVOT_DARK_MS = 100
PIVOT_TIMEOUT_MS = 5000
# Bay exits: reverse straight; each wheel stops once its side sensor is on the main line.
REVERSE_DUTY = 0.60
REVERSE_TIMEOUT_MS = 4000
DROPOFF_FORWARD_MS = 900
# After opening at the dropoff, reverse this soon so the box is not knocked (23 Nov).
DROPOFF_RELEASE_MS = 300
DROPOFF_EXIT_PAUSE_MS = 0  # no extra stop before reversing out of the dropoff bay
# The loading bay line end only counts after this long ON the bay line (time spent off
# it recovering does not count), so slipping off just after the pivot is recovered
# instead of taken as the line end (17 Nov runs 5 and 9). Placeholder.
PICKUP_SPUR_MIN_MS = 800
# Reversing does not track straight, so the loading bay is left by backing up briefly
# and turning 180 degrees instead of reversing to the main line.
LOADING_REVERSE_MS = 1600  # doubled on 23 Nov (gripper runs)
# Driving back out of the loading bay the robot can meet the main line at an angle, so
# each side sensor lighting within this window of the other means the main line.
MAIN_LINE_PAIR_WINDOW_MS = 300
# The 180-degree turn stops on its second line: the fronts touch the neighbouring bay
# line once or twice depending on position (17 Nov runs 11 and 12), so contacts starting
# within TURN_180_MERGE_MS of the previous one ending count as the same line. A time
# minimum failed because the turn speed varied between runs (17 Nov runs 8-10).
TURN_180_LINE = 3  # 1.6 s back-up: main line, neighbouring bay line, own bay line
TURN_180_MERGE_MS = 400
# The 1.6 s back-up only sometimes reaches the main line, so the own bay line is the 3rd
# or the 2nd line. Own-line contacts came 3.5-4.8 s into the turn; wrong lines by 2.6 s.
# Stop on the 2nd line too if it starts this late (23 Nov: overshot past 360).
TURN_180_LATE_MS = 3000
# The 180-degree turn can be slow (17 Nov run 12 reached 180 just after 5 s).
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


# Message printed when the manoeuvre leading into each stage finishes.
_STAGE_MESSAGES = {
    "COUNT_PICKUP": "First corner pivot done: counting pickup branches",
    "PICKUP_SPUR": "Loading bay pivot done: driving to the line end",
    "PICKUP_EXIT": "Loading bay turn done: driving back to the main line",
    "COUNT_DROPOFF": "Main line pivot done: counting right branches to dropoff",
    "DROPOFF_FORWARD": "Dropoff pivot done: driving forward",
    "TO_HOME_CORNER": "Dropoff exit done: driving to the home corner",
    "TO_FINISH": "Home corner pivot done: driving to start area",
}



# Reusable gripper definitions retained from the vehicle-tuned pivot route.
# Competition entries select routes while sharing these same action definitions.
# No position, contact or secured-payload feedback is available on the three-wire servo.
GRIPPER_GPIO = 15
GRIPPER_PWM_HZ = 50
GRIPPER_MIN_US = 500
GRIPPER_MAX_US = 2500
GRIPPER_SPAN_DEG = 270
GRIPPER_WAIT_MS = 3000
PICKUP_CLOSE_WAIT_MS = 2000
# The arm was refitted on 23 November 2026 because 270 degrees (the servo's limit) did
# not close far enough. The current startup opening is 180 degrees.
GRIPPER_OPEN_DEG = 180
GRIPPER_CLOSED_DEG = 195
# Tilt servo on J36 = Servo 2 (GP13), open/close on J35 = Servo 1 (GP15); identified by
# moving GP13 on 23 November 2026. 0 degrees is tilted up, 15 degrees is down; the
# allowed range is 0..15. Carry tilted up; tilt down to pick up and to put down.
TILT_GPIO = 13
TILT_DOWN_DEG = 15
TILT_CARRY_DEG = 0
# Pickup closes during its GRIPPER_WAIT_MS stop and tilts up once the 180 turn is done.
# Dropoff tilts down, then opens after this delay within its stop.
TILT_STEP_MS = 1500
# After the loading bay line end is confirmed, drive this much further forward before
# closing, so the gripper reaches the box (23 Nov: it stopped short).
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


def run_slow_line(pins, drive, clock, output=print, *, gripper=None, start_on_return=False):
    """Follow the route until the start box is reached, an error occurs or it is stopped.

    start_on_return starts on the main line just past the loading bay, facing the
    dropoff bays, as after the loading bay exit.
    """
    try:
        drive.stop()
        if gripper is None:
            return "A configured gripper port is required; stopped"
        initial = tuple(pin.value() for pin in pins)
        output("Powered line drive | %s | %s | loading bay %d, dropoff bay %d" % (
            POWERED_ROUTE_REVISION, "dropoff and return" if start_on_return else "full route",
            LOADING_BAY, DROPOFF_BAY))
        output("Start sensors FL/FR/SL/SR=%s" % "".join(map(str, initial)))
        if initial[:2] != (1, 1):
            return "Place both front sensors on the line and restart"
        if not start_on_return and initial != (1, 1, 0, 0):
            return "At the start, place only the two front sensors on the line"
        stage = "COUNT_DROPOFF" if start_on_return else "TO_FIRST_CORNER"
        action = None
        next_stage = None
        forward_started = None
        last_feedback = None
        steer = 0
        lost_since = None
        last_front_side = None
        corner_side = None
        corner_samples = 0
        branch_count = 0
        branch_armed = False
        branch_samples = 0
        clear_samples = 0
        end_samples = 0
        exit_left_seen = None
        exit_right_seen = None
        spur_on_line_ms = 0
        previous_now = None
        side_marker = _DualSideMarker()
        finish_marker_seen = False
        finish_samples = 0
        departure_started_at = None if start_on_return else clock.now_ms()
        start_marker_passed = start_on_return
        start_marker_seen = False
        start_clear_samples = 0

        while True:
            now = clock.now_ms()
            pattern = read_drive_pattern(pins, drive)
            front_left, front_right, left, right = pattern
            mode = stage
            if stage == "PICKUP_SPUR" and action is None and (front_left or front_right):
                spur_on_line_ms += clock.diff_ms(now, previous_now)
            previous_now = now
            if not start_marker_passed:
                # Track marker clearance even while its side readings cannot affect driving.
                if left and right:
                    start_marker_seen = True
                if start_marker_seen:
                    start_clear_samples = start_clear_samples + 1 if not (left or right) else 0
                    start_marker_passed = start_clear_samples >= MARKER_CONFIRMATIONS

            main_line_reached = False
            if stage == "PICKUP_EXIT" and action is None:
                if left:
                    exit_left_seen = now
                if right:
                    exit_right_seen = now
                main_line_reached = (
                    exit_left_seen is not None and exit_right_seen is not None
                    and abs(clock.diff_ms(exit_left_seen, exit_right_seen)) <= MAIN_LINE_PAIR_WINDOW_MS)
            if action is not None:
                mode = stage + " | " + action.label
                result = action.step(drive, clock, now, pattern, output)
                if result == "DONE":
                    action = None
                    stage = next_stage
                    steer = 0
                    lost_since = None
                    last_front_side = None
                    exit_left_seen = None
                    exit_right_seen = None
                    spur_on_line_ms = 0
                    branch_count = 0
                    branch_armed = False
                    branch_samples = 0
                    clear_samples = 0
                    end_samples = 0
                    side_marker = _DualSideMarker()
                    forward_started = now
                    drive.write(FOLLOW_DUTY, RIGHT_FOLLOW_DUTY)
                    output(_STAGE_MESSAGES[stage])
                    if stage == "PICKUP_EXIT":
                        # Carry tilted up only once turned around (23 Nov).
                        _tilt(gripper, "tilt_carry")
                        output("Gripper: tilt up to carry commanded")
                elif result is not None:
                    return result
            elif stage == "DROPOFF_FORWARD":
                if clock.diff_ms(now, forward_started) < DROPOFF_FORWARD_MS:
                    drive.write(FOLLOW_DUTY, RIGHT_FOLLOW_DUTY)
                else:
                    drive.stop()
                    action = _GripThenMove(gripper, "OPEN",
                                           lambda started: _BayExit("Dropoff", started, pause_ms=DROPOFF_EXIT_PAUSE_MS), now)
                    next_stage = "TO_HOME_CORNER"
                    action.step(drive, clock, now, pattern, output)
                    output("Dropoff forward done: opening gripper before reversing")
            elif (stage == "PICKUP_SPUR" and not any(pattern)
                  and spur_on_line_ms >= PICKUP_SPUR_MIN_MS):
                drive.stop()
                end_samples += 1
                if end_samples >= MARKER_CONFIRMATIONS:
                    grip = _GripThenMove(gripper, "CLOSE", _Turnaround, now)
                    if PICKUP_END_FORWARD_MS > 0:
                        action = _ForwardThen(PICKUP_END_FORWARD_MS, grip, now)
                    else:
                        action = grip
                    next_stage = "PICKUP_EXIT"
                    action.step(drive, clock, now, pattern, output)
                    output("Loading bay line ended: closing gripper before backing up")
            elif main_line_reached:
                # Leaving the loading bay: both side sensors have crossed the main line.
                mode = stage + " | MAIN LINE"
                drive.write(FOLLOW_DUTY, RIGHT_FOLLOW_DUTY)
                action, next_stage = _Pivot("RIGHT", now), "COUNT_DROPOFF"
                output("Main line reached: pivoting RIGHT toward dropoff")
            elif not (front_left or front_right):
                # Front sensors off the line: look for a corner, or arc back to the line.
                mode = stage + " | SEEK"
                end_samples = 0
                steer = max(steer - STEER_STEP, min(steer + STEER_STEP, 0))
                if lost_since is None:
                    lost_since = now
                    output("Front sensors off line")
                if clock.diff_ms(now, lost_since) >= LINE_LOST_LIMIT_MS:
                    return "Front sensors off the line for too long; stopped"
                side = None
                if stage == "TO_FIRST_CORNER":
                    ignore_start_sides = (clock.diff_ms(now, departure_started_at)
                                          < START_SIDE_IGNORE_MS)
                    if start_marker_passed and not ignore_start_sides and left != right:
                        side = "LEFT" if left else "RIGHT"
                    needed = SIDE_CONFIRMATIONS
                elif stage == "TO_HOME_CORNER" and right:
                    side = "RIGHT"
                    needed = MARKER_CONFIRMATIONS
                corner_samples = (corner_samples + 1 if side == corner_side else 1) if side else 0
                corner_side = side
                if side and corner_samples >= needed:
                    drive.write(FOLLOW_DUTY, RIGHT_FOLLOW_DUTY)
                    action = _Pivot(side, now)
                    next_stage = "COUNT_PICKUP" if stage == "TO_FIRST_CORNER" else "TO_FINISH"
                    output("Corner: pivoting " + side)
                elif last_front_side and stage not in ("TO_FIRST_CORNER", "TO_HOME_CORNER",
                                                       "PICKUP_EXIT"):
                    # Drifted off a straight: the line is on the side last seen.
                    mode = stage + " | RECOVER " + last_front_side
                    if last_front_side == "LEFT":
                        drive.write(RECOVER_INNER_DUTY, RIGHT_FOLLOW_DUTY)
                    else:
                        drive.write(FOLLOW_DUTY, RECOVER_INNER_DUTY)
                else:
                    drive.write(FOLLOW_DUTY + steer, RIGHT_FOLLOW_DUTY - steer)
            else:
                lost_since = None
                corner_side = None
                corner_samples = 0
                end_samples = 0
                last_front_side = ("LEFT" if not front_right else
                                   "RIGHT" if not front_left else None)
                if stage in ("COUNT_PICKUP", "COUNT_DROPOFF"):
                    if stage == "COUNT_PICKUP":
                        clear, seen = not (left or right), left != right
                        needed, target, side = SIDE_CONFIRMATIONS, pickup_branches(), "LEFT"
                        bay_stage = "PICKUP_SPUR"
                    else:
                        clear, seen = not right, right
                        needed, target, side = MARKER_CONFIRMATIONS, dropoff_branches(), "RIGHT"
                        bay_stage = "DROPOFF_FORWARD"
                    if clear:
                        clear_samples = min(clear_samples + 1, SIDE_CONFIRMATIONS)
                        branch_armed = branch_armed or clear_samples == SIDE_CONFIRMATIONS
                        branch_samples = 0
                    else:
                        clear_samples = 0
                        branch_samples = branch_samples + 1 if branch_armed and seen else 0
                        if branch_samples >= needed:
                            branch_count += 1
                            branch_armed = False
                            branch_samples = 0
                            output("%s branch %d/%d" % (side, branch_count, target))
                            if branch_count == target:
                                extra = BAY_PIVOT_EXTRA_MS if bay_stage == "PICKUP_SPUR" else 0
                                action, next_stage = _PivotPlus(_Pivot(side, now), extra), bay_stage
                                output("Pivoting %s into the bay" % side)
                if stage == "TO_FINISH":
                    if not finish_marker_seen:
                        finish_marker_seen = side_marker.observe(left and right)
                    elif pattern == (1, 1, 0, 1):
                        finish_samples += 1
                        if finish_samples >= MARKER_CONFIRMATIONS:
                            return "Start area marker detected; stopped"
                    else:
                        finish_samples = 0
                if action is not None:
                    drive.write(FOLLOW_DUTY, RIGHT_FOLLOW_DUTY)
                else:
                    # A positive error steers right by increasing the left-wheel command.
                    error = front_right - front_left
                    if error:
                        target_steer = error * (BAY_ONE_SIDE_STEER if stage == "PICKUP_SPUR"
                                                else ONE_SIDE_STEER)
                        steer = max(steer - STEER_RAMP, min(steer + STEER_RAMP, target_steer))
                    else:
                        steer = max(steer - STEER_STEP, min(steer + STEER_STEP, 0))
                    mode = stage + (" | CORRECT RIGHT" if steer > 0 else
                                    " | CORRECT LEFT" if steer < 0 else " | STRAIGHT")
                    base = MAIN_FOLLOW_DUTY if stage in MAIN_LINE_STAGES else FOLLOW_DUTY
                    drive.write(base + steer, base - steer)
            feedback = (pattern, mode)
            if feedback != last_feedback:
                output("FL/FR/SL/SR=%s | %s" % ("".join(map(str, pattern)), mode))
                last_feedback = feedback
            clock.sleep_ms(POLL_MS)
    finally:
        drive.stop()


import time

# Unmodified support definitions from timing.py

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

# Unmodified support definitions from drivers/motion_ports.py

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

# Unmodified support definitions from line_test_1116/line_test_hardware.example.py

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


# Direct links between adjacent rack spurs. The final/selected bay still uses
# the original reverse/180-degree departure. Durations need vehicle tuning.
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
# Provisional, user-approved reset strategy: turn towards the ramp, then reverse
# slowly to the all-HIGH starting pose. These are not measured vehicle settings.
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


def _competition_routes():
    """Load live test controllers lazily, avoiding module-import cycles."""
    try:
        from . import a_lower_test, a_upper_test, b_lower_test, b_upper_test
    except ImportError:
        import a_lower_test, a_upper_test, b_lower_test, b_upper_test
    return tuple(entry.CompetitionController for entry in (
        a_lower_test, a_upper_test, b_lower_test, b_upper_test))


class CompetitionMission:
    """Run all four route tests with bounded, sensor-confirmed home resets.

    Completed rounds count route execution, not verified physical deliveries.
    Default factories are the same controllers used by the four test entries.
    """

    def __init__(self, drive, clock, gripper, output=print, *,
                 route_factories=None, detector=None, test_pickup_bays=None):
        if (type(HOME_RESET_REVERSE_DUTY) not in (int, float)
                or not 0 < HOME_RESET_REVERSE_DUTY <= 1
                or type(HOME_RESET_TIMEOUT_MS) is not int
                or not 0 < HOME_RESET_TIMEOUT_MS < (1 << 29)
                or type(HOME_RESET_CONFIRMATIONS) is not int
                or HOME_RESET_CONFIRMATIONS < 1
                or type(HOME_RESET_AXLE_MS) is not int
                or not 0 <= HOME_RESET_AXLE_MS < (1 << 29)):
            raise ValueError("Invalid home reset configuration")
        self.factories = tuple(_competition_routes() if route_factories is None else route_factories)
        if len(self.factories) != 4:
            raise ValueError("Exactly four route controllers are required")
        if test_pickup_bays is not None:
            test_pickup_bays = tuple(test_pickup_bays)
            if len(test_pickup_bays) != 4 or any(
                    bay is not None and (type(bay) is not int or not 1 <= bay <= 6)
                    for bay in test_pickup_bays):
                raise ValueError("Use four test pickup selections, each None or an integer in 1..6")
        self.drive = drive
        self.clock = clock
        self.gripper = gripper
        self.output = output
        self.detector = detector
        self.test_pickup_bays = test_pickup_bays
        self.profile = {"name": "First competition: Loading 1 -> 2 -> 3 -> 4"}
        self.state = "READY"
        self.round_index = 0
        self.completed_rounds = 0
        self.current = None
        self.reset = None
        self.prepared_at = None
        self.terminal = None
        self.route_complete = False

    @property
    def stage(self):
        if self.state == "RUN_ROUND":
            return "ROUND_%d | %s" % (self.round_index + 1, self.current.stage)
        return self.state

    @property
    def action(self):
        if self.state == "RESET_HOME":
            return self.reset
        return self.current.action if self.state == "RUN_ROUND" else None

    def stop(self, message="Competition stopped"):
        if self.terminal is None:
            self.terminal = message
            self.state = "DONE" if self.route_complete else "STOPPED"
            self.reset = None
        try:
            try:
                if self.current is not None:
                    self.current.stop(message)
            finally:
                self.drive.stop()
        except BaseException:
            self.state = "FAULT"
            self.route_complete = False
            self.terminal = "Competition shutdown failed; drive stop is unconfirmed"
            raise
        return self.terminal

    def _begin_round(self, pattern):
        options = {"detector": self.detector}
        if self.test_pickup_bays is not None:
            options["test_pickup_bay"] = self.test_pickup_bays[self.round_index]
        self.current = self.factories[self.round_index](
            self.drive, self.clock, self.gripper, self.output, **options)
        self.state = "RUN_ROUND"
        self.output("ROUND %d/4 starting | %s" % (self.round_index + 1, FIRST_COMPETITION_REVISION))
        result = self.current.start(pattern)
        return None if result is None else self.stop("Round start failed: " + str(result))

    def start(self, pattern):
        self.drive.stop()
        if self.state != "READY":
            raise ValueError("Create a new mission for a deliberate new start")
        try:
            return self._begin_round(tuple(pattern))
        except BaseException:
            self.stop("Competition start error; stopped")
            raise

    def step(self, pattern):
        try:
            return self._step(tuple(pattern))
        except BaseException:
            self.stop("Competition error; stopped")
            raise

    def _finish_mission(self):
        self.route_complete = True
        return self.stop("All four Competition routes complete; stopped")

    def _make_home_reset(self, now):
        # A routes finish eastbound and B routes westbound in the fixed test plan.
        return _HomeReset("LEFT" if self.round_index < 2 else "RIGHT", now)

    def _after_home_reset(self, pattern, now):
        self.reset = None
        self.drive.stop()
        self.gripper.open()
        _tilt(self.gripper, "tilt_down")
        self.prepared_at = now
        self.state = "PREPARE_NEXT"
        self.output("Start pose confirmed: opening and tilting down; stopped for %d ms" % GRIPPER_WAIT_MS)

    def _step(self, pattern):
        if self.terminal is not None:
            self.drive.stop()
            return self.terminal
        if len(pattern) != 4 or any(type(v) is not int or v not in (0, 1) for v in pattern):
            return self.stop("Invalid line sensor reading; competition stopped")
        if self.state == "READY":
            return self.stop("Explicit start required; competition stopped")
        now = self.clock.now_ms()
        if self.state == "RUN_ROUND":
            result = self.current.step(pattern)
            if result is None:
                return None
            # Never infer success from a printed message or a STOPPED state.
            if self.current.route_complete is not True:
                return self.stop("Round %d failed: %s" % (self.round_index + 1, result))
            self.completed_rounds += 1
            self.output("ROUND %d/4 route complete (not grip/release verification)" % self.completed_rounds)
            if self.completed_rounds == 4:
                return self._finish_mission()
            self.reset = self._make_home_reset(now)
            self.state = "RESET_HOME"
            self.drive.stop()
        elif self.state == "RESET_HOME":
            result = self.reset.step(self.drive, self.clock, now, pattern, self.output)
            if result == "DONE":
                return self._after_home_reset(pattern, now)
            if result is not None:
                return self.stop(result)
        elif self.state == "PREPARE_NEXT":
            self.drive.stop()
            if pattern != (1, 1, 1, 1):
                return self.stop("Start pose lost while preparing the next round; stopped")
            if self.clock.diff_ms(now, self.prepared_at) >= GRIPPER_WAIT_MS:
                self.round_index += 1
                return self._begin_round(pattern)
        else:
            return self.stop("Invalid competition state; stopped")
        return None


def run_competition(pins, drive, clock, gripper, output=print, **options):
    mission = CompetitionMission(drive, clock, gripper, output, **options)
    try:
        result = mission.start(tuple(pin.value() for pin in pins))
        previous = None
        while result is None:
            pattern = read_drive_pattern(pins, drive)
            result = mission.step(pattern)
            feedback = (pattern, mission.stage,
                        mission.action.label if mission.action is not None else "FOLLOW")
            if feedback != previous:
                output("FL/FR/SL/SR=%s | %s | %s" %
                       ("".join(map(str, pattern)), feedback[1], feedback[2]))
                previous = feedback
            if result is None:
                clock.sleep_ms(POLL_MS)
        return result
    finally:
        mission.stop()


def board_main():
    """Wait for GP22, then run the four current routes with Hall sorting."""
    try:
        from . import polarity_competition
    except ImportError:
        import polarity_competition
    polarity_competition.button_main()


if __name__ == "__main__":
    # Bind the running script as the shared action module before loading route
    # entries. This avoids loading a second copy with separate tuning globals.
    import sys
    _package = globals().get("__package__")
    _shared_name = (_package + "." if _package else "") + "first_competition"
    sys.modules[_shared_name] = sys.modules[__name__]
    board_main()
