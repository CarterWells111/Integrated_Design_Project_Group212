"""Continuous low-duty line following using the four confirmed digital sensors.

Route, with every turn a pivot in place:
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
POWERED_ROUTE_REVISION = "pivot-route-v19"

# Loading bays are numbered 1-6 from the dropoff end of the main line.
LOADING_BAY = 3
# Dropoff bay 1 is the green bay nearer the start corner, 2 the one nearer the loading bays.
DROPOFF_BAY = 2

FOLLOW_DUTY = 0.60
RIGHT_FOLLOW_DUTY = 0.60
# Steering: with only one front sensor on the line, ramp firmly toward it by
# STEER_RAMP per reading up to ONE_SIDE_STEER. With both on, fade the correction by
# STEER_STEP per reading so the robot carries past the line edge toward the centre.
ONE_SIDE_STEER = 0.12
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
PIVOT_DUTY = 0.50
PIVOT_STOP_MS = 150
PIVOT_MIN_MS = 300
PIVOT_CONFIRMATIONS = 1
# A fast sweep can pass the both-fronts moment between readings, so each front sensor
# lighting within this window of the other also counts as both on the line.
PIVOT_PAIR_WINDOW_MS = 100
# Both fronts dark this long ends a line contact (and leaving the starting line).
PIVOT_DARK_MS = 100
PIVOT_TIMEOUT_MS = 5000
# Bay exits: reverse straight; each wheel stops once its side sensor is on the main line.
REVERSE_DUTY = 0.50
REVERSE_TIMEOUT_MS = 4000
DROPOFF_FORWARD_MS = 1000
# The loading bay line end only counts after this long ON the bay line (time spent off
# it recovering does not count), so slipping off just after the pivot is recovered
# instead of taken as the line end (17 Nov runs 5 and 9). Placeholder.
PICKUP_SPUR_MIN_MS = 800
# Reversing does not track straight, so the loading bay is left by backing up briefly
# and turning 180 degrees instead of reversing to the main line.
LOADING_REVERSE_MS = 800
# Driving back out of the loading bay the robot can meet the main line at an angle, so
# each side sensor lighting within this window of the other means the main line.
MAIN_LINE_PAIR_WINDOW_MS = 300
# The 180-degree turn stops on its second line: the fronts touch the neighbouring bay
# line once or twice depending on position (17 Nov runs 11 and 12), so contacts starting
# within TURN_180_MERGE_MS of the previous one ending count as the same line. A time
# minimum failed because the turn speed varied between runs (17 Nov runs 8-10).
TURN_180_LINE = 2
TURN_180_MERGE_MS = 400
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
                 timeout_ms=PIVOT_TIMEOUT_MS):
        self.side = side
        self.axle_ms = axle_ms
        self.line_number = line_number
        self.merge_ms = merge_ms
        self.timeout_ms = timeout_ms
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
                    output("Pivot %s: line contact %d/%d at %d ms%s" % (
                        self.side, self.contacts, self.line_number, elapsed,
                        "" if gap is None else ", %d ms gap" % gap))
            if self.in_contact and self.contacts >= self.line_number:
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
        if ready:
            # Stop while confirming so the line is not swept past.
            drive.stop()
        elif self.side == "LEFT":
            drive.write(-PIVOT_DUTY, PIVOT_DUTY)
        else:
            drive.write(PIVOT_DUTY, -PIVOT_DUTY)
        return None


class _Turnaround:
    """Back up briefly from the loading bay line end, then pivot left 180 degrees."""

    def __init__(self, now):
        self.label = "BACK UP"
        self.started = now
        self.pivot = None

    def step(self, drive, clock, now, pattern, output):
        """Drive one tick. Return "DONE", an error message, or None while running."""
        if self.pivot is not None:
            return self.pivot.step(drive, clock, now, pattern, output)
        elapsed = clock.diff_ms(now, self.started)
        if elapsed < PIVOT_STOP_MS:
            drive.stop()
        elif elapsed < PIVOT_STOP_MS + LOADING_REVERSE_MS:
            drive.write(-REVERSE_DUTY, -REVERSE_DUTY)
        else:
            drive.stop()
            # The fronts are back on the bay line, so they must leave it before lines
            # are counted: the neighbouring bay line, then the own bay line at 180.
            self.pivot = _Pivot("LEFT", now, axle_ms=0, line_number=TURN_180_LINE,
                                merge_ms=TURN_180_MERGE_MS, timeout_ms=TURN_180_TIMEOUT_MS)
            self.label = "TURN 180"
            output("Loading bay: backed up, turning 180 degrees")
        return None


class _BayExit:
    """Reverse out of a bay spur, square up on the main line, then pivot left onto it."""

    def __init__(self, bay, now):
        self.bay = bay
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
        if elapsed < PIVOT_STOP_MS:
            drive.stop()
            return None
        if elapsed >= PIVOT_STOP_MS + REVERSE_TIMEOUT_MS:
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


def run_slow_line(pins, drive, clock, output=print, *, start_on_return=False):
    """Follow the route until the start box is reached, an error occurs or it is stopped.

    start_on_return starts on the main line just past the loading bay, facing the
    dropoff bays, as after the loading bay exit.
    """
    try:
        drive.stop()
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
            pattern = tuple(pin.value() for pin in pins)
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
                elif result is not None:
                    return result
            elif stage == "DROPOFF_FORWARD":
                if clock.diff_ms(now, forward_started) < DROPOFF_FORWARD_MS:
                    drive.write(FOLLOW_DUTY, RIGHT_FOLLOW_DUTY)
                else:
                    drive.stop()
                    action, next_stage = _BayExit("Dropoff", now), "TO_HOME_CORNER"
                    output("Dropoff forward done: reversing to the main line")
            elif (stage == "PICKUP_SPUR" and not any(pattern)
                  and spur_on_line_ms >= PICKUP_SPUR_MIN_MS):
                drive.stop()
                end_samples += 1
                if end_samples >= MARKER_CONFIRMATIONS:
                    action, next_stage = _Turnaround(now), "PICKUP_EXIT"
                    output("Loading bay line ended: backing up")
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
                                action, next_stage = _Pivot(side, now), bay_stage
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
                        target_steer = error * ONE_SIDE_STEER
                        steer = max(steer - STEER_RAMP, min(steer + STEER_RAMP, target_steer))
                    else:
                        steer = max(steer - STEER_STEP, min(steer + STEER_STEP, 0))
                    mode = stage + (" | CORRECT RIGHT" if steer > 0 else
                                    " | CORRECT LEFT" if steer < 0 else " | STRAIGHT")
                    drive.write(FOLLOW_DUTY + steer, RIGHT_FOLLOW_DUTY - steer)
            feedback = (pattern, mode)
            if feedback != last_feedback:
                output("FL/FR/SL/SR=%s | %s" % ("".join(map(str, pattern)), mode))
                last_feedback = feedback
            clock.sleep_ms(POLL_MS)
    finally:
        drive.stop()
