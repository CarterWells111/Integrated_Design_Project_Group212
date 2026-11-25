"""Polarity planning layer: Hall classification, destination choice, cross-side route."""

import unittest

from Competition import field_map, polarity_competition as pc, route_common
from test_competition_routes import RouteRig

core = route_common.core


class FakeADC:
    def __init__(self, volts):
        self.volts = volts

    def read_u16(self):
        return int(self.volts * 65535 / pc.HALL_VREF)


class BayHall:
    """Reports a magnet only at one bay of the current controller."""

    def __init__(self, rig, bay, polarity):
        self.rig, self.bay, self.polarity = rig, bay, polarity
        self.baseline = 1.9

    def classify(self):
        if self.rig.controller.bay == self.bay:
            return self.polarity, 1.9 + (0.3 if self.polarity == "N" else -0.3)
        return None, 1.9


def polarity_rig(index, bay, polarity, free=None):
    rig = RouteRig.__new__(RouteRig)
    RouteRig.__init__(rig, pc.a_upper_test)  # Builds the fake clock/drive/servo.
    rig.messages.clear()
    rig.free = free if free is not None else {s: list(n) for s, n in pc.SIDE_LOADINGS.items()}
    route = pc.polarity_route(pc.ROUTE_BASES[index])
    rig.controller = route(rig, rig, rig, rig.messages.append,
                           hall=BayHall(rig, bay, polarity), free=rig.free)
    line_end = rig.line_end

    def line_end_then_hall():
        # The bay end now drives in, reads and backs up before the original decision.
        line_end()
        rig.until(lambda: not isinstance(rig.controller.action, pc._HallApproach), bits="0000")
    rig.line_end = line_end_then_hall
    return rig


def begin(rig):
    """RouteRig.begin, with the first-corner side taken from the route (A or B)."""
    c = rig.controller
    if c.upper:
        return rig.begin()
    c.start((1, 1, 1, 1))
    rig.feed("1111", 60 + route_common.lower.START_FORWARD_MS // core.POLL_MS)
    rig.feed("0000", 20)
    rig.feed("1100", 3)
    rig.feed("1100", 5)
    rig.feed("1111", 5)
    rig.feed("1100", 5)
    rig.until(lambda: rig.diff_ms(rig.now, c.departure_started) >= core.START_SIDE_IGNORE_MS)
    rig.feed("0010" if c.outer_inward == "LEFT" else "0001", core.SIDE_CONFIRMATIONS)
    rig.pivot_to("COUNT_FIRST")


def loading_and_home(rig):
    """RouteRig.loading_and_home without its B-lower-specific wheel check."""
    c = rig.controller
    if c.upper:
        rig.descend()
        target, side = field_map.first_branch(c.outer_aisle, c.destination), c.outer_inward
    else:
        target, side = c._loading_branch_target(), route_common.opposite(c.spur_side)
    for unused in range(target):
        rig.row(side)
    rig.pivot_to("LOADING_FORWARD")
    rig.until(lambda: c.action is not None)
    rig.until(lambda: "REVERSE" in c.action.label)
    rig.feed("0011", core.MARKER_CONFIRMATIONS)
    rig.pivot_to("TO_HOME_CORNER")
    rig.feed("0010" if c.rack == "A" else "0001", core.SIDE_CONFIRMATIONS)
    rig.pivot_to("TO_FINISH")
    rig.feed("1100", core.MARKER_CONFIRMATIONS)
    rig.feed("1111", core.MARKER_CONFIRMATIONS)
    return rig.feed("1110" if c.rack == "A" else "1101", core.MARKER_CONFIRMATIONS)


def finish_from_outer_corner(rig):
    """Other-aisle loading, release and home, as the upper routes do it."""
    c = rig.controller
    rig.feed("0001" if c.rack == "A" else "0010", core.SIDE_CONFIRMATIONS)
    rig.pivot_to("COUNT_OUTER_LOADING")
    for unused in range(field_map.first_branch(c.outer_aisle, c.destination)):
        rig.row(c.outer_inward)
    rig.pivot_to("LOADING_FORWARD")
    rig.until(lambda: c.action is not None)
    rig.until(lambda: "REVERSE" in c.action.label)
    rig.feed("0011", core.MARKER_CONFIRMATIONS)
    rig.pivot_to("TO_HOME_CORNER")
    rig.feed("0010" if c.rack == "A" else "0001", core.SIDE_CONFIRMATIONS)
    rig.pivot_to("TO_FINISH")
    rig.feed("1100", core.MARKER_CONFIRMATIONS)
    rig.feed("1111", core.MARKER_CONFIRMATIONS)
    return rig.feed("1110" if c.rack == "A" else "1101", core.MARKER_CONFIRMATIONS)


class HallSensorTests(unittest.TestCase):
    def test_classifies_against_measured_baseline(self):
        adc = FakeADC(1.9)
        hall = pc.HallSensor(adc)
        self.assertAlmostEqual(hall.calibrate(), 1.9, places=3)
        for volts, expected in ((1.95, None), (1.85, None), (2.01, "N"), (1.79, "S"),
                                (2.5, "N"), (1.2, "S")):
            adc.volts = volts
            self.assertEqual(hall.classify()[0], expected, volts)

    def test_classify_requires_calibration(self):
        with self.assertRaises(ValueError):
            pc.HallSensor(FakeADC(1.9)).classify()


class PolarityRouteTests(unittest.TestCase):
    def test_same_side_picks_first_magnet_and_uses_usual_loading(self):
        # (route index, polarity on its own side)
        for index, polarity in ((0, "N"), (1, "N"), (2, "S"), (3, "S")):
            with self.subTest(route=index):
                rig = polarity_rig(index, 3, polarity)
                c = rig.controller
                begin(rig)
                for bay in (1, 2, 3):
                    rig.visit(bay, take=bay == 3)
                self.assertEqual(c.destination, c.profile["destination"])
                self.assertNotIn(c.destination, rig.free[pc.POLARITY_SIDE[polarity]])
                self.assertIn("route test complete", loading_and_home(rig))
                self.assertEqual([e[1] for e in rig.servo], ["CLOSE", "UP", "DOWN", "OPEN"])
                self.assertTrue(all(e[2] == 3 for e in rig.servo))

    def test_destination_falls_back_to_free_loading_on_that_side(self):
        rig = polarity_rig(0, 2, "N", free={"A": ["Loading 2"], "B": ["Loading 3", "Loading 4"]})
        begin(rig)
        rig.visit(1)
        rig.visit(2, take=True)
        self.assertEqual(rig.controller.destination, "Loading 2")
        self.assertEqual(rig.free["A"], [])
        self.assertIn("route test complete", loading_and_home(rig))

    def test_full_side_leaves_the_box(self):
        rig = polarity_rig(0, 1, "S", free={"A": ["Loading 1"], "B": []})
        begin(rig)
        rig.visit(1)  # Magnet seen, but no free loading on the south side.
        self.assertEqual(rig.controller.stage, "SPUR_IN")
        self.assertEqual(rig.controller.bay, 2)
        self.assertFalse(rig.controller.pickup_commanded)

    def test_upper_rack_turns_to_polarity_side_at_ramp_base(self):
        for index, polarity, side in ((1, "S", "B"), (3, "N", "A")):
            with self.subTest(route=index):
                rig = polarity_rig(index, 2, polarity)
                c = rig.controller
                begin(rig)
                rig.visit(1)
                rig.visit(2, take=True)
                self.assertEqual(c.rack, side)
                self.assertEqual(c.destination, pc.SIDE_LOADINGS[side][0])
                self.assertIn("route test complete", loading_and_home(rig))

    def test_lower_rack_other_side_crosses_via_bottom_line(self):
        for index, polarity, new_side in ((0, "S", "B"), (2, "N", "A")):
            with self.subTest(route=index):
                rig = polarity_rig(index, 4, polarity)
                c = rig.controller
                old_corner = c.home_corner
                begin(rig)
                for bay in (1, 2, 3):
                    rig.visit(bay)
                self.assertEqual(c.bay, 4)
                rig.line_end()
                rig.turnaround()
                rig.feed("1100")
                rig.feed("1111")
                rig.pivot_to("TO_CROSS_CORNER")  # Was COUNT_LOADING for this aisle.
                self.assertTrue(c.cross)
                # Down the aisle: side branches are ignored, the corner pivots.
                rig.feed("1101" if old_corner == "LEFT" else "1110", 10)
                self.assertEqual(c.stage, "TO_CROSS_CORNER")
                rig.feed("0010" if old_corner == "LEFT" else "0001", core.SIDE_CONFIRMATIONS)
                rig.pivot_to("TO_OUTER_CORNER")
                self.assertEqual(c.rack, new_side)
                rig.feed("1101" if new_side == "B" else "1110", 5)  # Home T: keep going.
                self.assertEqual(c.stage, "TO_OUTER_CORNER")
                self.assertIn("route test complete", finish_from_outer_corner(rig))
                self.assertEqual([e[1] for e in rig.servo], ["CLOSE", "UP", "DOWN", "OPEN"])


class HallApproachTests(unittest.TestCase):
    def test_bay_end_drives_in_reads_then_backs_up_the_same_time(self):
        rig = polarity_rig(2, 1, "S")
        c = rig.controller
        begin(rig)
        for unused in range(3):
            rig.row(c.spur_side)
        rig.pivot_to("SPUR_IN")
        rig.feed("1100", 100)
        rig.feed("0000", core.MARKER_CONFIRMATIONS)
        self.assertIsInstance(c.action, pc._HallApproach)
        start = len(rig.commands)
        rig.until(lambda: not isinstance(c.action, pc._HallApproach), bits="0000")
        moves = [cmd[1:] for cmd in rig.commands[start:]]
        forward = sum(1 for m in moves if m == (core.FOLLOW_DUTY, core.RIGHT_FOLLOW_DUTY))
        back = sum(1 for m in moves if m == (-core.FOLLOW_DUTY, -core.RIGHT_FOLLOW_DUTY))
        self.assertEqual(forward, back)
        self.assertGreaterEqual(forward, pc.HALL_APPROACH_MS // core.POLL_MS - 1)
        self.assertIn("SOUTH", " ".join(rig.messages))
        self.assertTrue(c.pickup_commanded)


class DropoffExitTests(unittest.TestCase):
    def test_exit_pivot_keeps_turning_after_finding_the_main_line(self):
        rig = polarity_rig(0, 2, "N")
        c = rig.controller
        begin(rig)
        rig.visit(1)
        rig.visit(2, take=True)
        for unused in range(c._loading_branch_target()):
            rig.row(route_common.opposite(c.spur_side))
        rig.pivot_to("LOADING_FORWARD")
        rig.until(lambda: c.action is not None)
        self.assertIsInstance(c.action, pc._ExtraTurn)
        rig.until(lambda: "REVERSE" in c.action.label)
        rig.feed("0011", core.MARKER_CONFIRMATIONS)
        # Drive the pivot like RouteRig.pivot_to: axle drive, dark sweep, then the line.
        rig.feed("1100", (core.AXLE_ALIGN_MS + core.PIVOT_STOP_MS) // core.POLL_MS)
        rig.feed("0000", (core.PIVOT_MIN_MS + core.PIVOT_DARK_MS) // core.POLL_MS + 2)
        rig.until(lambda: c.action.done_at is not None, bits="1100", limit=50)
        found = len(rig.commands)
        rig.until(lambda: c.stage == "TO_HOME_CORNER" and c.action is None, bits="1100", limit=50)
        extra = [cmd[1:] for cmd in rig.commands[found:] if cmd[1] * cmd[2] < 0]
        self.assertGreaterEqual(len(extra), pc.DROPOFF_EXIT_EXTRA_MS // core.POLL_MS - 1)
        self.assertEqual(len(set(extra)), 1)  # Same pivot direction throughout.


class RampDutyTests(unittest.TestCase):
    def test_upper_racks_use_the_polarity_ramp_duty(self):
        for index, upper in ((0, False), (1, True), (2, False), (3, True)):
            rig = polarity_rig(index, 1, "N")
            if upper:
                self.assertEqual(rig.controller.profile["ramp_duty"], pc.POLARITY_RAMP_DUTY)


class UpperPivotDutyTests(unittest.TestCase):
    def test_upper_pivots_use_stronger_duty_and_restore_default(self):
        default = core.PIVOT_DUTY
        rig = polarity_rig(1, 1, "N")
        c = rig.controller
        rig.begin()
        rig.row(c.spur_side)
        rig.feed("1100", (core.AXLE_ALIGN_MS + core.PIVOT_STOP_MS) // core.POLL_MS + 1)
        pivots = [cmd[1:] for cmd in rig.commands if cmd[1] * cmd[2] < 0]
        self.assertTrue(pivots)
        self.assertTrue(all(abs(l) == pc.POLARITY_UPPER_PIVOT_DUTY for l, r in pivots))
        self.assertEqual(core.PIVOT_DUTY, default)
        lower = polarity_rig(0, 1, "N")
        begin(lower)
        lower_pivots = [cmd[1:] for cmd in lower.commands if cmd[1] * cmd[2] < 0]
        self.assertTrue(lower_pivots)
        self.assertTrue(all(abs(l) == default for l, r in lower_pivots))


class PolarityMissionTests(unittest.TestCase):
    def test_home_reset_turns_from_the_side_the_round_finished_on(self):
        rig = RouteRig(pc.a_upper_test)
        mission = pc.PolarityMission(rig, rig, rig, rig.messages.append,
                                     hall=pc.HallSensor(FakeADC(1.9)))
        mission.start((1, 1, 1, 1))
        self.assertAlmostEqual(mission.hall.baseline, 1.9, places=3)
        self.assertEqual(mission.reverse_drive.last, mission.current.reverse_drive.last)
        mission.current.rack = "B"  # Pretend round 1 delivered on the right side.
        mission.current.route_complete = True
        mission.current.terminal = "done"
        mission.step((1, 1, 0, 1))
        self.assertEqual(mission.state, "RESET_HOME")
        self.assertIn("RIGHT", mission.reset.label)


if __name__ == "__main__":
    unittest.main()
