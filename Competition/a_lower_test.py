"""A1L..A6L -> Loading 1 -> home, using the preserved vehicle-tuned actions.

Upload this file, field_map.py and first_competition.py together.
Run this file explicitly and type start. Importing it never enables hardware.
"""

try:
    from . import first_competition as core
    from . import field_map
except ImportError:
    import first_competition as core
    import field_map


REVISION = "competition-a-lower-v10-spur-end-guard"
START_FORWARD_MS = 600
AL_BAY_LINK_REVERSE_MS = 1800
AL_BAY_LINK_FORWARD_MS = 800
AL_PICKUP_TURN_CONTACTS = 4
PICKUP_REVERSE_MS = 1700
SPUR_RECOVERY_GUARD_MS = 2000
PICKUP_AREA_DUTY_BOOST = 0.05
AL_PICKUP_TURN_CONFIRMATIONS = core.TURN_FRONT_PAIR_CONFIRMATIONS
# Explicit AL serial-run override: the board's cached support may have older tuning.
START_GRIPPER_OPEN_DEG = 180
# Explicit test selection until a real magnetic detector is installed.
# None visits all six bays without closing the claw. This is NOT sensor evidence.
TEST_PICKUP_BAY = 6
LEG_TIMEOUT_MS = 60000  # Provisional per-stage guard; calibrate on the vehicle.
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


def run_route(pins, drive, clock, gripper, output=print, **options):
    controller = CompetitionController(drive, clock, gripper, output, **options)
    try:
        result = controller.start(tuple(pin.value() for pin in pins))
        output("Competition route | " + REVISION + " | FL/FR/SL/SR")
        previous = None
        while result is None:
            pattern = core.read_drive_pattern(pins, drive)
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


def board_main():
    """Console start; GP22 and Ctrl+C stop; no automatic mission restart."""
    core.GRIPPER_OPEN_DEG = START_GRIPPER_OPEN_DEG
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
            command = input("Type start for A1L..A6L -> Loading 1 -> home (q to quit): ").strip().lower()
            if command == "q":
                return
            if command != "start":
                continue
            try:
                clock = StopClock()
                if not button.value():
                    raise ButtonStop()
                if tuple(pin.value() for pin in pins) != (1, 1, 1, 1):
                    print("Place all four sensors HIGH, facing the ramp. No servo or motion command sent.")
                    continue
                core.open_gripper_before_route(gripper, drive, clock)
                print(run_route(pins, drive, clock, gripper))
            except ButtonStop:
                drive.stop()
                print("Stopped by button; release it before a deliberate new start")
                while not button.value():
                    core.time.sleep_ms(core.POLL_MS)
    except KeyboardInterrupt:
        print("Stopped")
    finally:
        drive.stop()


if __name__ == "__main__":
    board_main()
