"""Four-rack mission that delivers each box by magnetic polarity.

Planning layer only: line following, pivots, bay links, pickup turnaround,
ramp, loading entry and home return all reuse the existing Competition code.

For each rack (A lower, A upper, B lower, B upper, in that order):
- read the DRV5055 Hall sensor at each bay end; pick up at the first magnet;
- north -> a free loading area on the left (Loading 1/2),
  south -> a free loading area on the right (Loading 3/4);
- a lower-rack box for the other side is carried down its aisle, along the
  bottom line through home and into the other aisle;
- return home, reset to face the ramp, and start the next rack.
"""

try:
    from . import route_common as common
    from . import a_lower_test, a_upper_test, b_lower_test, b_upper_test
    from . import first_competition as mission_module
except ImportError:
    import route_common as common
    import a_lower_test, a_upper_test, b_lower_test, b_upper_test
    import first_competition as mission_module

core = common.core
POLARITY_REVISION = "polarity-competition-v39"

# DRV5055 Hall sensor on GP26 (ADC0, header pin 31). About 1.9 V with no magnet;
# north raises the voltage, south lowers it.
HALL_GPIO = 26
HALL_THRESHOLD_V = 0.10
HALL_SAMPLES = 16
HALL_VREF = 3.3
# The sensor only sees a box within a few cm (25 Nov). At each bay end, drive this
# much further in, stop and read, then back up the same amount before carrying on.
HALL_APPROACH_MS = 200
HALL_SETTLE_MS = 100
# North -> left side (A aisle), south -> right side (B aisle).
POLARITY_SIDE = {"N": "A", "S": "B"}
# Gripper open angle for this mission (smaller angles open the claw wider).
POLARITY_GRIPPER_OPEN_DEG = 180
# Turning 180 with a box can be slow: 25 Nov run timed out partway round at 8 s.
POLARITY_TURN_180_TIMEOUT_MS = 12000
# Upper racks: 0.60 stalled at the foot of the ramp (25 Nov). Must stay <= 1 - ONE_SIDE_STEER.
POLARITY_RAMP_DUTY = 0.80
# Upper racks: the pivot out of the bay after a pickup stopped short (25 Nov).
UPPER_PICKUP_EXIT_EXTRA_MS = 150
# Start/stop push button: GP22 (pin 29) to GND (pin 28), active low.
BUTTON_GPIO = 22
BUTTON_DEBOUNCE_MS = 50
ROUTE_TRACE_INTERVAL_MS = 100
ROUTE_TRACE_MAX_MESSAGES = 96
ROUTE_TRACE_FILE = "last_route.log"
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

    def classify(self):
        """Return ("N" | "S" | None, volts)."""
        if self.baseline is None:
            raise ValueError("Calibrate the Hall sensor before classifying")
        volts = self.volts()
        change = volts - self.baseline
        if change >= self.threshold_v:
            return "N", volts
        if change <= -self.threshold_v:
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
            self.controller.hall_reading = self.controller.hall.classify()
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
        return common.RouteController._at_spur_end(self.controller, now, self.reverse_powered)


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

    def stop(self):
        self.drive.stop()
        self.last = (0, 0)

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
        self.cross = False
        self.hall_reading = None

    def _set_side(self, side):
        for name, value in _side_geometry(side).items():
            setattr(self, name, value)

    def _begin(self, action, next_stage):
        if (self.upper and self.stage == "SPUR_EXIT" and self.pickup_commanded
                and next_stage in ("COUNT_DOWN_ROWS", "TO_BOX_EDGE")):
            action = _ExtraTurn(action, UPPER_PICKUP_EXIT_EXTRA_MS)
        common.RouteController._begin(self, action, next_stage)

    def _hall_status(self, status):
        self.output("Hall bay %s | baseline %.3f V | %s" % (
            self.slots[self.bay - 1], self.hall.baseline, status))

    def _at_spur_end(self, now):
        self._hall_status("triggered; awaiting reading")
        self.hall_reading = None
        self._begin(_HallApproach(self, now), self.stage)
        return None

    def _detect(self, name):
        polarity, volts = self.hall_reading or self.hall.classify()
        self.output("%s Hall %.3f V (baseline %.3f V): %s" % (
            name, volts, self.hall.baseline,
            {"N": "NORTH", "S": "SOUTH"}.get(polarity, "no magnet")))
        if polarity is None:
            return False
        side = POLARITY_SIDE[polarity]
        free = self.free[side]
        if not free:
            self.output("No free loading area for %s; leaving this box" % polarity)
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
        if stage == "SPUR_IN" and self.hall is not None:
            self._hall_status("entered; awaiting line end")
        if stage == "COUNT_LOADING":
            if self.cross:
                stage = "TO_CROSS_CORNER"
            elif self.pickup_commanded and self._loading_branch_count() == 0:
                stage = "TO_REENTRY_CORNER"
        if (self.stage == "LOADING_FORWARD" and stage == "TO_HOME_CORNER"
                and self.delivery_side is not None):
            self.free[self.delivery_side].remove(self.destination)
            self.output("Dropoff sequence complete at " + self.destination)
        common.RouteController._stage(self, stage, now)

    def _follow(self, pattern, now):
        stage = self.stage
        if stage not in ("TO_CROSS_CORNER", "TO_REENTRY_CORNER"):
            return common.RouteController._follow(self, pattern, now)
        # Treat it exactly like the existing home-corner approach (no recovery arc).
        self.stage = "TO_HOME_CORNER"
        try:
            return common.RouteController._follow(self, pattern, now)
        finally:
            self.stage = stage

    def _step(self, pattern):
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
        self.corner_samples = self.corner_samples + 1 if not (fl or fr) and seen else 0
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


def _a_lower_class():
    """A lower through the shared RouteController, using the A-lower settings."""

    class ALowerRoute(common.RouteController):
        def __init__(self, drive, clock, gripper, output=print, test_pickup_bay=None, detector=None):
            profile = {"name": "A lower", "rack": "A", "level": "L", "destination": "Loading 1",
                       "leg_timeout_ms": a_lower_test.LEG_TIMEOUT_MS, "ramp_duty": 0.60}
            common.RouteController.__init__(self, profile, drive, clock, gripper, output,
                                            test_pickup_bay, detector)
    return ALowerRoute


ROUTE_BASES = (_a_lower_class(), a_upper_test.CompetitionController,
               b_lower_test.CompetitionController, b_upper_test.CompetitionController)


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
                if not 0 < POLARITY_RAMP_DUTY <= 1 - core.ONE_SIDE_STEER:
                    raise ValueError("Ramp duty must leave room for steering corrections")
                self.profile["ramp_duty"] = POLARITY_RAMP_DUTY
    return PolarityRoute


class PolarityMission(mission_module.CompetitionMission):
    """The existing four-round mission with polarity-based pickup and delivery."""

    def __init__(self, drive, clock, gripper, output=print, hall=None):
        mission_module.CompetitionMission.__init__(
            self, _RecordingDrive(drive), clock, gripper, output,
            route_factories=tuple(polarity_route(base) for base in ROUTE_BASES))
        if hall is None:
            hall = board_hall_sensor()
        self.hall = hall
        gripper.open_deg = POLARITY_GRIPPER_OPEN_DEG
        core.TURN_180_TIMEOUT_MS = POLARITY_TURN_180_TIMEOUT_MS  # This mission's run only.
        self.free = {side: list(names) for side, names in SIDE_LOADINGS.items()}
        self.profile = {"name": "Polarity competition: 4 racks, N left / S right"}

    @property
    def reverse_drive(self):
        # Include home reset commands, which bypass the rack controller.
        return self.drive

    def _begin_round(self, pattern, from_ramp=False):
        self.current = self.factories[self.round_index](
            self.drive, self.clock, self.gripper, self.output, hall=self.hall, free=self.free)
        self.state = "RUN_ROUND"
        self.output("ROUND %d/4 starting | %s | free: %s" % (
            self.round_index + 1, POLARITY_REVISION, self.free))
        if from_ramp:
            result = self.current.start_from_ramp(pattern)
        else:
            result = self.current.start(pattern)
        return None if result is None else self.stop("Round start failed: " + str(result))

    def start(self, pattern):
        self.gripper.open()  # Re-open at this mission's wider angle.
        baseline = self.hall.calibrate()
        self.output("Hall baseline %.3f V (keep boxes away from the sensor at start)" % baseline)
        return mission_module.CompetitionMission.start(self, pattern)

    def _finish_mission(self):
        remaining = [name for side in SIDE_LOADINGS for name in self.free[side]]
        if remaining:
            return self.stop("Delivery incomplete. No completed dropoff at: %s; stopped" %
                             ", ".join(remaining))
        self.route_complete = True
        return self.stop("All four loading areas received a completed dropoff sequence; stopped")

    def _make_home_reset(self, now):
        side = "LEFT" if self.current.rack == "A" else "RIGHT"
        return mission_module._HomeReset(side, now, reverse_to_start=self.round_index != 0)

    def _after_home_reset(self, pattern, now):
        if self.round_index != 0:
            return mission_module.CompetitionMission._after_home_reset(self, pattern, now)
        self.reset = None
        self.round_index += 1
        return self._begin_round(pattern, from_ramp=True)


def board_main():
    """Console start (as the other Competition entries)."""
    common.board_main(PolarityMission, "Polarity competition: 4 racks, N left / S right")


def _save_route_trace(messages):
    try:
        with open(ROUTE_TRACE_FILE, "w") as stream:
            stream.write(POLARITY_REVISION + "\n")
            for message in messages:
                stream.write(message + "\n")
    except OSError as error:
        print("Route trace unavailable: " + str(error))


def button_main():
    run_button_mission(PolarityMission, "First competition")


def run_button_mission(factory, name):
    """Button start/stop: press and release GP22 to start; press again to stop."""
    from machine import Pin, PWM
    core.GRIPPER_OPEN_DEG = POLARITY_GRIPPER_OPEN_DEG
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

    messages = []
    hall_by_bay = {}

    def record(message):
        if message.startswith("Hall bay "):
            hall_by_bay[message.split(" | ", 1)[0]] = message
            return
        if len(messages) == ROUTE_TRACE_MAX_MESSAGES:
            messages.pop(0)
        messages.append(message)

    pins = tuple(Pin(gpio, Pin.IN) for gpio in core.SENSOR_GPIOS)
    left_dir, left_pwm, unused = core.DRIVE_MOTORS[0]
    drive = core.build_drive(Pin, PWM, motor_config=(
        (left_dir, left_pwm, core.POWERED_LEFT_FORWARD_SIGN), core.DRIVE_MOTORS[1]))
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
            messages.clear()
            hall_by_bay.clear()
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
                _save_route_trace(list(hall_by_bay.values()) + messages)
            print(result)
    except KeyboardInterrupt:
        print("Stopped")
    finally:
        drive.stop()


if __name__ == "__main__":
    import sys
    _package = globals().get("__package__")
    _shared = (_package + "." if _package else "") + "first_competition"
    sys.modules.setdefault(_shared, mission_module)
    button_main()
