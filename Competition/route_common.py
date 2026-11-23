"""Shared execution for the three additional Competition test entries.

The existing A-lower entry and the copied vehicle-tuned actions stay unchanged.
Only the selected entry calls board_main; imports do not initialise hardware.
"""

try:
    from . import a_lower_test as lower
    from . import field_map
except ImportError:
    import a_lower_test as lower
    import field_map

core = lower.core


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


class RouteController(lower.CompetitionController):
    """Profile-specific route using the original pivot, reverse and servo actions."""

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
        self.rack = rack
        self.upper = level == "U"
        self.slots = field_map.rack_slots(rack, level)
        self.destination = destination
        self.outer_aisle = "LEFT_LOWER" if rack == "A" else "RIGHT_LOWER"
        # Facing north: upper A is left, upper B right; lower racks are inward.
        self.spur_side = ("LEFT" if rack == "A" else "RIGHT") if self.upper else (
            "RIGHT" if rack == "A" else "LEFT")
        self.outer_inward = "RIGHT" if rack == "A" else "LEFT"
        self.home_corner = opposite(self.outer_inward)
        self.start_side = "LEFT" if rack == "A" else "RIGHT"
        lower.CompetitionController.__init__(self, drive, clock, gripper, output,
                                             test_pickup_bay, detector)

    def _reset(self, now):
        lower.CompetitionController._reset(self, now)
        self.branch = BranchCounter(self.upper and self.stage in (
            "COUNT_FIRST", "COUNT_NEXT", "COUNT_DOWN_ROWS"))
        self.crossing = BothSidesGate()

    def _stage(self, stage, now):
        self.stage = stage
        self._reset(now)
        self.output("STAGE %s | %s | %s" % (stage, self.slots[self.bay - 1], self.destination))

    def _pivot(self, physical_side, now, bay=False):
        action = core._Pivot(physical_side, now)
        return core._PivotPlus(action, core.BAY_PIVOT_EXTRA_MS) if bay else action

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
            self._begin(self._reflect(lower._StartTurn(now), self.start_side == "RIGHT"), "DEPART")
            self.output("Initial pivot " + self.start_side + "; ignore the departure crossing")
        if self.detector is None:
            self.output("TEST pickup: %s; no magnetic detection or secured-grip evidence" %
                        ("none" if self.test_pickup_bay is None else self.slots[self.test_pickup_bay - 1]))
        return None

    def _at_spur_end(self, now):
        name = self.slots[self.bay - 1]
        take = self.bay == self.test_pickup_bay if self.detector is None else self.detector(name)
        if type(take) is not bool:
            return self.stop(name + " magnetic reading uncertain or invalid; stopped")
        self.output("%s line end: %s %s" % (name, "TEST" if self.detector is None else "DETECTOR",
                                           "PICK" if take else "SKIP"))
        if take:
            self.pickup_commanded = True
            action = core._GripThenMove(self.gripper, "CLOSE", core._Turnaround, now)
            if core.PICKUP_END_FORWARD_MS > 0:
                action = core._ForwardThen(core.PICKUP_END_FORWARD_MS, action, now)
        else:
            action = core._Turnaround(now)
        # The source turnaround turns LEFT in a westbound spur. Reflect it for
        # eastbound spurs, preserving its contact-count, time and reverse logic.
        self._begin(self._reflect(action, self.spur_side == "RIGHT"), "SPUR_EXIT")
        return None

    def _follow(self, pattern, now):
        # Preserve front-sensor ramp/fade and recovery; use the profile's explicit
        # provisional ramp duty where the vehicle may still be on the slope.
        if self.upper and self.stage in ("BOX_DEPART", "BOX_EXIT_CROSS", "BOX_EXIT_CLEAR",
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
                return self.stop("Front sensors off the line for too long; stopped")
            self.steer = max(self.steer - core.STEER_STEP,
                             min(self.steer + core.STEER_STEP, 0))
            if self.last_front_side and self.stage not in (
                    "DEPART", "TO_FIRST_CORNER", "TO_HOME_CORNER", "TO_OUTER_CORNER", "SPUR_EXIT"):
                if self.last_front_side == "LEFT":
                    self.drive.write(core.RECOVER_INNER_DUTY, core.RIGHT_FOLLOW_DUTY)
                else:
                    self.drive.write(core.FOLLOW_DUTY, core.RECOVER_INNER_DUTY)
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
        delta = self.clock.diff_ms(now, self.previous_now)
        self.previous_now = now
        if self.action is not None:
            result = self.action.step(self.drive, self.clock, now, pattern, self.output)
            if result == "DONE":
                self.action = None
                self._stage(self.next_stage, now)
                if self.stage == "DEPART":
                    self.departure_started = now
                if self.stage == "SPUR_EXIT" and self.pickup_commanded:
                    core._tilt(self.gripper, "tilt_carry")
                if self.stage == "TO_HOME_CORNER":
                    self.dropoff_commanded = self.pickup_commanded
                self.drive.write(core.FOLLOW_DUTY, core.RIGHT_FOLLOW_DUTY)
            elif result is not None:
                return self.stop(result)
            return None
        if self.clock.diff_ms(now, self.stage_started) >= self.profile["leg_timeout_ms"]:
            return self.stop(self.stage + " stage timed out; stopped")
        fl, fr, left, right = pattern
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
            if self.crossing.observe(pattern):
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
                self.start_high_samples = self.start_high_samples + 1 if left and right else 0
                self.start_cross_seen = self.start_high_samples >= core.MARKER_CONFIRMATIONS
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
                target = (1 if self.upper else field_map.first_branch(self.outer_aisle, self.slots[0]))
                target = 1 if self.stage == "COUNT_NEXT" else target
                next_stage = "SPUR_IN"
            elif self.stage == "COUNT_DOWN_ROWS":
                side, target, next_stage = opposite(self.spur_side), self.bay - 1, "TO_BOX_EDGE"
            elif self.stage == "COUNT_LOADING":
                side = opposite(self.spur_side)
                target = field_map.return_branches(self.outer_aisle, self.slots[self.bay - 1], self.destination)
                next_stage = "LOADING_FORWARD"
            else:
                side = self.outer_inward
                target = field_map.first_branch(self.outer_aisle, self.destination)
                next_stage = "LOADING_FORWARD"
            if self.branch.observe(pattern, side):
                self.output("%s branch %d/%d | %s" % (side, self.branch.count, target, self.stage))
                if self.branch.count == target:
                    if next_stage == "TO_BOX_EDGE":
                        self.output("Upper row 1 passed: next fresh crossing is the box edge")
                        self._stage("TO_BOX_EDGE", now)
                    else:
                        name = self.slots[self.bay - 1] if next_stage == "SPUR_IN" else self.destination
                        self.output("Pivoting %s into %s" % (side, name))
                        self._begin(self._pivot(side, now, bay=next_stage == "SPUR_IN"), next_stage)
                        return None
        elif self.stage == "SPUR_IN":
            if fl or fr:
                self.spur_on_line_ms += delta
            if not any(pattern) and self.spur_on_line_ms >= core.PICKUP_SPUR_MIN_MS:
                self.drive.stop()
                self.end_samples += 1
                if self.end_samples >= core.MARKER_CONFIRMATIONS:
                    return self._at_spur_end(now)
                return None
            self.end_samples = 0
        elif self.stage == "SPUR_EXIT":
            if left:
                self.exit_left_seen = now
            if right:
                self.exit_right_seen = now
            if (self.exit_left_seen is not None and self.exit_right_seen is not None
                    and abs(self.clock.diff_ms(self.exit_left_seen, self.exit_right_seen))
                    <= core.MAIN_LINE_PAIR_WINDOW_MS):
                if self.pickup_commanded or self.bay == 6:
                    side = opposite(self.spur_side)
                    next_stage = ("COUNT_DOWN_ROWS" if self.bay > 1 else "TO_BOX_EDGE") if self.upper else "COUNT_LOADING"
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
            else:
                factory = lambda started: core._BayExit("Dropoff", started,
                                                       pause_ms=core.DROPOFF_EXIT_PAUSE_MS)
                action = (core._GripThenMove(self.gripper, "OPEN", factory, now)
                          if self.pickup_commanded else factory(now))
                self._begin(self._reflect(action, self.rack == "A"), "TO_HOME_CORNER")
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


def run_route(controller_factory, pins, drive, clock, gripper, output=print, **options):
    controller = controller_factory(drive, clock, gripper, output, **options)
    try:
        result = controller.start(tuple(pin.value() for pin in pins))
        output("Competition route | " + controller.profile["name"] + " | FL/FR/SL/SR")
        previous = None
        while result is None:
            pattern = tuple(pin.value() for pin in pins)
            result = controller.step(pattern)
            feedback = (pattern, controller.stage,
                        controller.action.label if controller.action is not None else "FOLLOW")
            if feedback != previous:
                output("FL/FR/SL/SR=%s | %s | %s" %
                       ("".join(map(str, pattern)), feedback[1], feedback[2]))
                previous = feedback
            if result is None:
                clock.sleep_ms(core.POLL_MS)
        return result
    finally:
        controller.stop()


def board_main(controller_factory, name):
    """Reuse verified wiring; console start and GP22/Ctrl+C stop only."""
    core._valid_gripper_angles(core.GRIPPER_OPEN_DEG, core.GRIPPER_CLOSED_DEG)
    from machine import Pin, PWM

    button = Pin(22, Pin.IN, Pin.PULL_UP)

    class ButtonStop(Exception):
        pass

    class StopClock(core.SystemClock):
        def sleep_ms(self, duration):
            if not button.value():
                raise ButtonStop()
            core.time.sleep_ms(duration)

    pins = tuple(Pin(gpio, Pin.IN) for gpio in core.SENSOR_GPIOS)
    left_dir, left_pwm, unused = core.DRIVE_MOTORS[0]
    drive = core.build_drive(Pin, PWM, motor_config=(
        (left_dir, left_pwm, core.POWERED_LEFT_FORWARD_SIGN), core.DRIVE_MOTORS[1]))
    try:
        gripper = core.ServoGripper(Pin, PWM, core.GRIPPER_OPEN_DEG, core.GRIPPER_CLOSED_DEG,
                                   tilt_gpio=core.TILT_GPIO)
        while True:
            command = input("Type start for %s (q to quit): " % name).strip().lower()
            if command == "q":
                return
            if command != "start":
                continue
            try:
                clock = StopClock()
                if not button.value():
                    raise ButtonStop()
                if tuple(pin.value() for pin in pins) != (1, 1, 1, 1):
                    print("Face the ramp with all four sensors HIGH. No servo or motion command sent.")
                    continue
                core.open_gripper_before_route(gripper, drive, clock)
                print(run_route(controller_factory, pins, drive, clock, gripper))
            except ButtonStop:
                drive.stop()
                print("Stopped by button; release it before a deliberate new start")
                while not button.value():
                    core.time.sleep_ms(core.POLL_MS)
    except KeyboardInterrupt:
        print("Stopped")
    finally:
        drive.stop()
