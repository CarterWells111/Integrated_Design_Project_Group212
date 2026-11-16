"""Continuous low-duty line following using the four confirmed digital sensors."""

# Front-left, front-right, side-left, side-right.
SENSOR_GPIOS = (20, 19, 21, 18)
# Left motor forward sign observed on the assembled vehicle.
POWERED_LEFT_FORWARD_SIGN = 1
FOLLOW_DUTY = 0.60
RIGHT_FOLLOW_DUTY = 0.60
TURN_OUTER_DUTY = 0.429
FINAL_RIGHT_OUTER_DUTY = 0.484
TURN_INNER_DUTY = 0.154
PICKUP_UTURN_DUTY = 0.38
UNLOAD_PIVOT_DUTY = 0.39
UNLOAD_UTURN_DUTY = 0.3645
CORNER_APPROACH_LIMIT_MS = 5000
STEER_HISTORY_SAMPLES = 5
STEER_PER_SAMPLE = 0.02
STEER_STEP = 0.03
UNLOAD_SIDE_STEER_MULTIPLIER = 5
POLL_MS = 10
START_SIDE_IGNORE_MS = 3000
SIDE_CONFIRMATIONS = 5
PICKUP_BRANCH = 5
POWERED_ROUTE_REVISION = "pickup-left-sweep-v17"
PICKUP_LINE_CONFIRMATIONS = 5
RETURN_BRANCH = 2
UNLOAD_APPROACH_MS = 500
UNLOAD_SPEED_SCALE = 0.75
UNLOAD_STOP_MS = 150
RETURN_RIGHT_CONFIRMATIONS = 3
MARKER_CONFIRMATIONS = 3
# Minimum drive times before line reacquisition can confirm a turn.
TURN_90_MIN_MS = 1800
PICKUP_TURN_MIN_MS = 2000
# Calibrate the pickup half-turn time at PICKUP_UTURN_DUTY on the chassis.
PICKUP_UTURN_MIN_MS = 2000
PICKUP_UTURN_TIMEOUT_MS = 5000
UNLOAD_UTURN_MIN_MS = 3600


def _drive_turn(drive, side, *, outer_duty=TURN_OUTER_DUTY):
    if side == "LEFT":
        drive.write(TURN_INNER_DUTY, outer_duty)
    else:
        drive.write(outer_duty, TURN_INNER_DUTY)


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


def run_slow_line(pins, drive, clock, output=print, *, start_on_return=False):
    """Follow straights and unambiguous corners until stopped or timed out."""
    try:
        drive.stop()
        initial = tuple(pin.value() for pin in pins)
        output("Powered line drive | %s | %s" % (POWERED_ROUTE_REVISION,
                                               "unload and return" if start_on_return else "full route"))
        output("Start sensors FL/FR/SL/SR=%s" % "".join(map(str, initial)))
        if initial[:2] != (1, 1):
            return "Place both front sensors on the line and restart"
        if not start_on_return and initial != (1, 1, 0, 0):
            return "At the start, place only the two front sensors on the line"
        last_feedback = None
        steer = 0
        return_corner_samples = 0
        steer_history = []
        candidate = None
        side_samples = 0
        approach_started = None
        turning = None
        turn_started = None
        departed_line = False
        centered_samples = 0
        counting_branches = False
        branch_count = 0
        branch_armed = False
        branch_side = None
        branch_samples = 0
        clear_samples = 0
        pickup_aligned = False
        pickup_line_samples = 0
        pickup_front_pair_seen = False
        pickup_uturn_started = None
        pickup_left_phase = "WAIT LEFT HIGH"
        pickup_left_samples = 0
        pickup_alignment_samples = 0
        returning_from_pickup = False
        returning = start_on_return
        return_corner_complete = start_on_return
        unload_approach_started = None
        unload_stopped_at = None
        unload_exit_samples = 0
        return_branch_count = 0
        return_branch_samples = 0
        return_clear_samples = 0
        return_branch_armed = False
        return_branch_aligned = False
        side_marker = _DualSideMarker()
        departure_started_at = None if start_on_return else clock.now_ms()
        start_marker_passed = start_on_return
        start_marker_seen = False
        start_clear_samples = 0
        finish_marker_seen = False
        finish_samples = 0
        return_uturn = False
        unload_entered = False
        unload_side_steering = False
        home_stage = None
        pickup_end_samples = 0

        while True:
            now = clock.now_ms()
            pattern = tuple(pin.value() for pin in pins)
            front_left, front_right, left, right = pattern
            ignore_start_sides = (departure_started_at is not None
                                  and clock.diff_ms(now, departure_started_at) < START_SIDE_IGNORE_MS)
            if not start_marker_passed:
                # Track marker clearance even while its side readings cannot affect driving.
                if left and right:
                    start_marker_seen = True
                if start_marker_seen:
                    start_clear_samples = start_clear_samples + 1 if not (left or right) else 0
                    start_marker_passed = start_clear_samples >= MARKER_CONFIRMATIONS
            if return_uturn or pickup_uturn_started is not None:
                if pickup_uturn_started is None:
                    pickup_uturn_started = now
                mode = "RETURN U-TURN" if return_uturn else "PICKUP U-TURN"
                minimum_ms = UNLOAD_UTURN_MIN_MS if return_uturn else PICKUP_UTURN_MIN_MS
                elapsed_ms = clock.diff_ms(now, pickup_uturn_started)
                if not return_uturn and elapsed_ms >= PICKUP_UTURN_TIMEOUT_MS:
                    return "Pickup U-turn timed out (%s); stopped" % pickup_left_phase
                turn_can_align = elapsed_ms >= minimum_ms
                front_pair_ready = turn_can_align and front_left and front_right
                if return_uturn:
                    exit_ready = front_pair_ready
                else:
                    # Observe the left sensor's complete sweep before checking the fronts.
                    if pickup_left_phase != "WAIT FRONT PAIR":
                        front_pair_ready = False
                        expect_left_high = pickup_left_phase == "WAIT LEFT HIGH"
                        matching = bool(left) == expect_left_high
                        pickup_left_samples = pickup_left_samples + 1 if matching else 0
                        if pickup_left_samples >= MARKER_CONFIRMATIONS:
                            pickup_left_samples = 0
                            if expect_left_high:
                                pickup_left_phase = "WAIT LEFT LOW"
                                output("Pickup U-turn left sensor lit: continuing to turn")
                            else:
                                pickup_left_phase = "WAIT FRONT PAIR"
                                output("Pickup U-turn left sensor cleared: checking front pair")
                    pickup_alignment_samples = pickup_alignment_samples + 1 if front_pair_ready else 0
                    exit_ready = pickup_alignment_samples >= SIDE_CONFIRMATIONS
                    mode += " | " + pickup_left_phase
                if not turn_can_align:
                    mode += " | MIN TURN"
                if exit_ready:
                    if return_uturn:
                        home_stage = "AT_CROSSING_APPROACH" if pattern == (1, 1, 0, 0) else "TO_CROSSING"
                        crossing_line_samples = 0
                        crossing_marker_samples = 0
                        return_branch_aligned = False
                        unload_side_steering = False
                        steer_history.clear()
                        steer = 0
                        return_uturn = False
                        message = "Return U-turn aligned: driving to crossing"
                    else:
                        returning_from_pickup = True
                        message = "Pickup U-turn aligned after %d ms: following pickup exit" % (
                            clock.diff_ms(now, pickup_uturn_started))
                    pickup_uturn_started = None
                    pickup_aligned = False
                    returning = True
                    mode = "RETURN STRAIGHT"
                    drive.write(FOLLOW_DUTY, RIGHT_FOLLOW_DUTY)
                    output(message)
                elif front_pair_ready and not return_uturn:
                    # Stop turning while confirming the return line so it is not swept past.
                    drive.stop()
                    mode += " | HOLD ALIGNMENT"
                else:
                    duty = UNLOAD_UTURN_DUTY if return_uturn else PICKUP_UTURN_DUTY
                    drive.write(-duty, duty)
                feedback = (pattern, mode)
                if feedback != last_feedback:
                    output("FL/FR/SL/SR=%s | %s" % ("".join(map(str, pattern)), mode))
                    last_feedback = feedback
                clock.sleep_ms(POLL_MS)
                continue
            if (home_stage is None and return_corner_complete
                    and return_branch_count < RETURN_BRANCH and turning is None):
                if not right:
                    return_clear_samples = min(return_clear_samples + 1, SIDE_CONFIRMATIONS)
                    return_branch_armed |= return_clear_samples == SIDE_CONFIRMATIONS
                    return_branch_samples = 0
                else:
                    return_clear_samples = 0
                    if return_branch_armed:
                        return_branch_samples += 1
                        if return_branch_samples == RETURN_RIGHT_CONFIRMATIONS:
                            return_branch_count += 1
                            return_branch_armed = False
                            output("Return right branch %d/%d" % (return_branch_count, RETURN_BRANCH))
                            if return_branch_count == RETURN_BRANCH:
                                unload_approach_started = now
            if (unload_approach_started is not None
                    and clock.diff_ms(now, unload_approach_started) >= UNLOAD_APPROACH_MS):
                drive.stop()
                unload_approach_started = None
                unload_stopped_at = now
                output("Stopped before unloading right turn")
                clock.sleep_ms(POLL_MS)
                continue
            if unload_stopped_at is not None:
                if clock.diff_ms(now, unload_stopped_at) < UNLOAD_STOP_MS:
                    drive.stop()
                    clock.sleep_ms(POLL_MS)
                    continue
                unload_stopped_at = None
                turning = "RIGHT"
                turn_started = now
                departed_line = not (front_left and front_right)
                drive.write(UNLOAD_PIVOT_DUTY, -UNLOAD_PIVOT_DUTY)
                output("Turning RIGHT in place into unloading branch")
                clock.sleep_ms(POLL_MS)
                continue
            if return_branch_aligned:
                if not unload_side_steering and sum(pattern) >= 3:
                    unload_side_steering = True
                    steer_history.clear()
                    steer = 0
                if not unload_entered and pattern == (1, 1, 1, 1):
                    unload_entered = True
                    output("All sensors high: entered unloading area")
                if unload_entered and pattern == (0, 0, 0, 0):
                    drive.stop()
                    return_uturn = True
                    departed_line = True
                    output("All sensors low: starting unloading U-turn")
                    clock.sleep_ms(POLL_MS)
                    continue
            if home_stage == "TO_CROSSING":
                crossing_line_samples = (crossing_line_samples + 1
                                         if pattern == (1, 1, 0, 0) else 0)
                if crossing_line_samples >= MARKER_CONFIRMATIONS:
                    home_stage = "AT_CROSSING_APPROACH"
            elif home_stage == "AT_CROSSING_APPROACH":
                crossing_marker_samples = crossing_marker_samples + 1 if left and right else 0
                if crossing_marker_samples >= MARKER_CONFIRMATIONS:
                    home_stage = "TURN_AT_CROSSING"
                    turning = "RIGHT"
                    turn_started = now
                    departed_line = not (front_left or front_right)
                    _drive_turn(drive, turning)
                    output("Turning RIGHT at return crossing")
                    clock.sleep_ms(POLL_MS)
                    continue
            elif home_stage == "TO_FINISH":
                if not finish_marker_seen:
                    finish_marker_seen = side_marker.observe(left and right)
                elif pattern == (1, 1, 0, 1):
                    finish_samples += 1
                    if finish_samples >= MARKER_CONFIRMATIONS:
                        return "Start area marker detected; stopped"
                else:
                    finish_samples = 0
            if counting_branches and turning is None:
                side = ("LEFT" if left else "RIGHT") if left != right else None
                if not (left or right):
                    clear_samples = min(clear_samples + 1, SIDE_CONFIRMATIONS)
                    if clear_samples == SIDE_CONFIRMATIONS:
                        branch_armed = True
                else:
                    clear_samples = 0
                if branch_armed and side:
                    branch_samples = branch_samples + 1 if side == branch_side else 1
                    if branch_samples >= SIDE_CONFIRMATIONS:
                        branch_count += 1
                        branch_armed = False
                        if branch_count == PICKUP_BRANCH:
                            turning = "LEFT"
                            turn_started = now
                            departed_line = False
                            centered_samples = 0
                            drive.write(0, TURN_OUTER_DUTY)
                        output("Branch %d/%d (%s)" % (branch_count, PICKUP_BRANCH, side))
                        if turning:
                            output("Turning LEFT into pickup branch")
                            clock.sleep_ms(POLL_MS)
                            continue
                else:
                    branch_samples = 0
                branch_side = side
            if turning is not None and not returning and branch_count == PICKUP_BRANCH:
                # The fronts can leave the old line at different times. Neighboring
                # lines can light both fronts briefly or while a side is still on white.
                departed_line |= not (front_left and front_right)
                if (clock.diff_ms(now, turn_started) >= PICKUP_TURN_MIN_MS
                        and departed_line and (front_left or front_right) and not (left or right)):
                    pickup_line_samples += 1
                    pickup_front_pair_seen |= bool(front_left and front_right)
                else:
                    pickup_line_samples = 0
                    pickup_front_pair_seen = False
                if pickup_line_samples >= PICKUP_LINE_CONFIRMATIONS and pickup_front_pair_seen:
                    counting_branches = False
                    pickup_aligned = True
                    turning = None
                    output("Pickup branch aligned: driving to the line end")
                else:
                    drive.write(0, TURN_OUTER_DUTY)
                    feedback = (pattern, "PICKUP LEFT")
                    if feedback != last_feedback:
                        output("FL/FR/SL/SR=%s | PICKUP LEFT" % "".join(map(str, pattern)))
                        last_feedback = feedback
                    clock.sleep_ms(POLL_MS)
                    continue
            if pickup_aligned and not any(pattern):
                steer_history.clear()
                steer = 0
                pickup_end_samples += 1
                if pickup_end_samples == MARKER_CONFIRMATIONS:
                    pickup_uturn_started = now
                    drive.write(-PICKUP_UTURN_DUTY, PICKUP_UTURN_DUTY)
                    output("Pickup line ended: starting U-turn")
                    output("FL/FR/SL/SR=%s | PICKUP U-TURN | L=%+.3f R=%+.3f" %
                           ("".join(map(str, pattern)), -PICKUP_UTURN_DUTY, PICKUP_UTURN_DUTY))
                else:
                    drive.stop()
                clock.sleep_ms(POLL_MS)
                continue
            if turning is not None:
                steer_history = []
                steer = 0
                mode = turning
                turn_elapsed = clock.diff_ms(now, turn_started)
                if not (front_left or front_right):
                    departed_line = True
                # A counted branch can trigger while both front sensors are still on the old line.
                return_exit_ready = returning and (not return_corner_complete or departed_line)
                outbound_exit_ready = not returning and departed_line
                turn_can_align = turn_elapsed >= TURN_90_MIN_MS
                unloading_turn = returning and home_stage is None and return_branch_count == RETURN_BRANCH
                hold_unload_alignment = False
                if unloading_turn:
                    if not (front_left and front_right):
                        departed_line = True
                    hold_unload_alignment = turn_can_align and departed_line and front_left and front_right
                    unload_exit_samples = unload_exit_samples + 1 if hold_unload_alignment else 0
                    turn_complete = unload_exit_samples >= MARKER_CONFIRMATIONS
                else:
                    turn_complete = turn_can_align and front_left and front_right and (
                        return_exit_ready or outbound_exit_ready)
                if turn_complete:
                    if returning:
                        scale = UNLOAD_SPEED_SCALE if unloading_turn else 1
                        drive.write(FOLLOW_DUTY * scale, RIGHT_FOLLOW_DUTY * scale)
                        approach_started = None
                    else:
                        drive.stop()
                    centered_samples += 1
                    if returning or centered_samples >= 2:
                        if returning:
                            if home_stage == "TURN_AT_CROSSING":
                                home_stage = "TO_FIRST_CORNER"
                                output("Return crossing aligned: driving to first corner")
                            elif home_stage == "TURN_AT_FIRST_CORNER":
                                home_stage = "TO_FINISH"
                                side_marker = _DualSideMarker()
                                output("First corner aligned: driving to start area")
                            elif return_branch_count == RETURN_BRANCH:
                                return_branch_aligned = True
                                approach_started = None
                                output("Return branch aligned: driving to unloading area")
                            else:
                                return_corner_complete = True
                                returning_from_pickup = False
                                output("Return right turn complete: counting right branches")
                        else:
                            counting_branches = True
                            output("First turn complete: counting pickup branches")
                        turning = None
                else:
                    centered_samples = 0
                    if hold_unload_alignment:
                        drive.stop()
                        mode += " | HOLD ALIGNMENT"
                    elif unloading_turn:
                        drive.write(UNLOAD_PIVOT_DUTY, -UNLOAD_PIVOT_DUTY)
                    elif home_stage == "TURN_AT_FIRST_CORNER":
                        _drive_turn(drive, turning, outer_duty=FINAL_RIGHT_OUTER_DUTY)
                    else:
                        _drive_turn(drive, turning)
            elif (unload_approach_started is None and not return_branch_aligned
                  and not (front_left or front_right)):
                steer_history = []
                if pickup_aligned:
                    pickup_end_samples = 0
                    drive.write(FOLLOW_DUTY, RIGHT_FOLLOW_DUTY)
                    clock.sleep_ms(POLL_MS)
                    continue
                mode = "SEEK SIDE LINE"
                steer = max(steer - STEER_STEP, min(steer + STEER_STEP, 0))
                if approach_started is None:
                    approach_started = now
                    output("Front sensor off line: approaching corner")
                if clock.diff_ms(now, approach_started) >= CORNER_APPROACH_LIMIT_MS:
                    return "Corner approach timed out without a confirmed side line"
                side = ("LEFT" if left else "RIGHT") if left != right else None
                if ignore_start_sides or not start_marker_passed:
                    side = None
                side_samples = (side_samples + 1 if side == candidate else 1) if side else 0
                candidate = side
                at_first_corner = home_stage == "TO_FIRST_CORNER" and right
                at_pickup_exit = returning and not return_corner_complete and (left or right)
                return_corner_samples = return_corner_samples + 1 if at_first_corner or at_pickup_exit else 0
                if at_first_corner and return_corner_samples >= MARKER_CONFIRMATIONS:
                    home_stage = "TURN_AT_FIRST_CORNER"
                    turning = "RIGHT"
                    turn_started = now
                    departed_line = True
                    _drive_turn(drive, turning, outer_duty=FINAL_RIGHT_OUTER_DUTY)
                    output("Turning RIGHT at the first corner")
                elif at_pickup_exit and return_corner_samples >= MARKER_CONFIRMATIONS:
                    turning = "RIGHT"
                    turn_started = now
                    _drive_turn(drive, turning)
                    output("Turning RIGHT toward start")
                elif not returning and not counting_branches and side_samples >= SIDE_CONFIRMATIONS:
                    turning = side
                    turn_started = now
                    departed_line = False
                    centered_samples = 0
                    candidate = None
                    side_samples = 0
                    approach_started = None
                    _drive_turn(drive, turning)
                    output("Turning " + turning)
                else:
                    drive.write(FOLLOW_DUTY + steer, RIGHT_FOLLOW_DUTY - steer)
            else:
                pickup_end_samples = 0
                return_corner_samples = 0
                approach_started = None
                candidate = None
                side_samples = 0
                use_side_sensors = return_branch_aligned and unload_side_steering
                # A positive error steers right by increasing the left-wheel command.
                error = (right - left) if use_side_sensors else (front_right - front_left)
                steer_history.append(error)
                if len(steer_history) > STEER_HISTORY_SAMPLES:
                    steer_history.pop(0)
                trend = sum(steer_history)
                # Earlier readings strengthen a matching error, but cannot command the opposite turn.
                if return_branch_aligned:
                    # React to the current side of the line even after a recent opposite error.
                    target = STEER_PER_SAMPLE * error * max(1, error * trend)
                    if error * steer < 0:
                        steer = 0
                else:
                    target = STEER_PER_SAMPLE * trend if error * trend > 0 else 0
                step = STEER_STEP
                if use_side_sensors:
                    target = max(-FOLLOW_DUTY, min(RIGHT_FOLLOW_DUTY, target * UNLOAD_SIDE_STEER_MULTIPLIER))
                    step *= UNLOAD_SIDE_STEER_MULTIPLIER
                steer = max(steer - step, min(steer + step, target))
                mode = ("CORRECT RIGHT" if steer > 0 else
                        "CORRECT LEFT" if steer < 0 else "STRAIGHT")
                scale = UNLOAD_SPEED_SCALE if return_branch_aligned else 1
                drive.write((FOLLOW_DUTY + steer) * scale,
                            (RIGHT_FOLLOW_DUTY - steer) * scale)
            if pickup_aligned:
                mode = "PICKUP SPUR | " + mode
            elif returning_from_pickup:
                mode = "PICKUP EXIT | " + mode
            feedback = (pattern, mode)
            if feedback != last_feedback:
                output("FL/FR/SL/SR=%s | %s" % ("".join(map(str, pattern)), mode))
                last_feedback = feedback
            clock.sleep_ms(POLL_MS)
    finally:
        drive.stop()
