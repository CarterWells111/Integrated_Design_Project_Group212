"""Shared execution for the three additional Competition test entries.

All four routes reuse the validated rack-link, reverse and pickup-return actions.
Only the selected entry calls board_main; imports do not initialise hardware.
"""

try:
    from . import a_lower_test as lower
    from . import field_map
except ImportError:
    import a_lower_test as lower
    import field_map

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


def board_main(controller_factory, name):
    """Reuse verified wiring; console start and GP22/Ctrl+C stop only."""
    core.GRIPPER_OPEN_DEG = lower.START_GRIPPER_OPEN_DEG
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
