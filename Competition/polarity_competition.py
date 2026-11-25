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
POLARITY_REVISION = "polarity-competition-v1"

# DRV5055 Hall sensor on GP26 (ADC0, header pin 31). About 1.9 V with no magnet;
# north raises the voltage, south lowers it.
HALL_GPIO = 26
HALL_THRESHOLD_V = 0.10
HALL_SAMPLES = 16
HALL_VREF = 3.3
# North -> left side (A aisle), south -> right side (B aisle).
POLARITY_SIDE = {"N": "A", "S": "B"}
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

    def _set_side(self, side):
        for name, value in _side_geometry(side).items():
            setattr(self, name, value)

    def _detect(self, name):
        polarity, volts = self.hall.classify()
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
        free.remove(destination)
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
        if stage == "COUNT_LOADING" and self.cross:
            stage = "TO_CROSS_CORNER"
        common.RouteController._stage(self, stage, now)

    def _follow(self, pattern, now):
        if self.stage != "TO_CROSS_CORNER":
            return common.RouteController._follow(self, pattern, now)
        # Treat it exactly like the existing home-corner approach (no recovery arc).
        self.stage = "TO_HOME_CORNER"
        try:
            return common.RouteController._follow(self, pattern, now)
        finally:
            self.stage = "TO_CROSS_CORNER"

    def _step(self, pattern):
        if (self.stage != "TO_CROSS_CORNER" or self.action is not None
                or self.terminal is not None or len(pattern) != 4
                or any(type(v) is not int or v not in (0, 1) for v in pattern)):
            return common.RouteController._step(self, pattern)
        # Lower rack, other side: down the aisle to its corner, then pivot along
        # the bottom line; the existing outer-corner stage finds the other aisle.
        now = self.clock.now_ms()
        self.previous_now = now
        if self.clock.diff_ms(now, self.stage_started) >= self.profile["leg_timeout_ms"]:
            return self.stop("TO_CROSS_CORNER stage timed out; stopped")
        fl, fr, left, right = pattern
        side = self.home_corner
        seen = left and not right if side == "LEFT" else right and not left
        self.corner_samples = self.corner_samples + 1 if not (fl or fr) and seen else 0
        if self.corner_samples >= core.SIDE_CONFIRMATIONS:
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


def polarity_route(base):
    class PolarityRoute(PolarityMixin, base):
        def __init__(self, drive, clock, gripper, output=print, hall=None, free=None):
            self._polarity_init(hall, free)
            base.__init__(self, drive, clock, gripper, output,
                          test_pickup_bay=None, detector=self._detect)
    return PolarityRoute


class _NoDrive:
    last = (0, 0)


class PolarityMission(mission_module.CompetitionMission):
    """The existing four-round mission with polarity-based pickup and delivery."""

    def __init__(self, drive, clock, gripper, output=print, hall=None):
        mission_module.CompetitionMission.__init__(
            self, drive, clock, gripper, output,
            route_factories=tuple(polarity_route(base) for base in ROUTE_BASES))
        if hall is None:
            from machine import ADC, Pin
            hall = HallSensor(ADC(Pin(HALL_GPIO)))
        self.hall = hall
        self.free = {side: list(names) for side, names in SIDE_LOADINGS.items()}
        self.profile = {"name": "Polarity competition: 4 racks, N left / S right"}

    @property
    def reverse_drive(self):
        # route_common.run_route prints the current wheel output each tick.
        if self.current is not None:
            return self.current.reverse_drive
        return _NoDrive

    def _begin_round(self, pattern):
        self.current = self.factories[self.round_index](
            self.drive, self.clock, self.gripper, self.output, hall=self.hall, free=self.free)
        self.state = "RUN_ROUND"
        self.output("ROUND %d/4 starting | %s | free: %s" % (
            self.round_index + 1, POLARITY_REVISION, self.free))
        result = self.current.start(pattern)
        return None if result is None else self.stop("Round start failed: " + str(result))

    def start(self, pattern):
        baseline = self.hall.calibrate()
        self.output("Hall baseline %.3f V (keep boxes away from the sensor at start)" % baseline)
        return mission_module.CompetitionMission.start(self, pattern)

    def _step(self, pattern):
        finishing = self.state == "RUN_ROUND"
        result = mission_module.CompetitionMission._step(self, tuple(pattern))
        if finishing and self.state == "RESET_HOME":
            # The base reset assumes each rack's own side. Turn to face the ramp
            # from the side this round actually finished on.
            side = "LEFT" if self.current.rack == "A" else "RIGHT"
            self.reset = mission_module._HomeReset(side, self.clock.now_ms())
        return result


def board_main():
    common.board_main(PolarityMission, "Polarity competition: 4 racks, N left / S right")


if __name__ == "__main__":
    import sys
    _package = globals().get("__package__")
    _shared = (_package + "." if _package else "") + "first_competition"
    sys.modules.setdefault(_shared, mission_module)
    board_main()
