"""Polarity planning layer: Hall classification, destination choice, cross-side route."""

import unittest

from Competition import field_map, polarity_competition as pc, route_common
from test_competition_routes import RouteRig
from test_competition import Rig
from test_first_competition import MissionRig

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
    if c.stage == "COUNT_OUTER_LOADING":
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
    return loading_and_home(rig)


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
    def test_a_upper_ramp_approach_without_a_crossing_times_out(self):
        rig = polarity_rig(1, 1, "N")
        c = rig.controller
        self.assertIsNone(c.start_from_ramp((1, 0, 0, 0)))
        rig.feed("1100", core.SIDE_CONFIRMATIONS)
        rig.feed("1110", core.MARKER_CONFIRMATIONS)
        self.assertIsNone(c.action)
        rig.now += c.profile["leg_timeout_ms"]
        self.assertIn("AU1_LOCK stage timed out", rig.feed("1110"))
        self.assertEqual(rig.command, (0, 0))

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
                self.assertIn(c.destination, rig.free[pc.POLARITY_SIDE[polarity]])
                self.assertIn("route test complete", loading_and_home(rig))
                self.assertNotIn(c.destination, rig.free[pc.POLARITY_SIDE[polarity]])
                self.assertEqual([e[1] for e in rig.servo], ["CLOSE", "UP", "DOWN", "OPEN"])
                self.assertTrue(all(e[2] == 3 for e in rig.servo))

    def test_destination_falls_back_to_free_loading_on_that_side(self):
        rig = polarity_rig(0, 2, "N", free={"A": ["Loading 2"], "B": ["Loading 3", "Loading 4"]})
        begin(rig)
        rig.visit(1)
        rig.visit(2, take=True)
        self.assertEqual(rig.controller.destination, "Loading 2")
        self.assertEqual(rig.free["A"], ["Loading 2"])
        self.assertIn("route test complete", loading_and_home(rig))
        self.assertEqual(rig.free["A"], [])

    def test_empty_a_lower_bays_use_their_configured_turn_after_reversing(self):
        rig = polarity_rig(0, None, None)
        c = rig.controller
        begin(rig)
        for unused in range(3):
            rig.row(c.spur_side)
        rig.pivot_to("SPUR_IN")
        for bay in range(1, 7):
            with self.subTest(bay=bay):
                self.assertEqual(c.bay, bay)
                rig.line_end()
                self.assertFalse(c.pickup_commanded)
                rig.until(lambda: rig.command == (-0.60, -0.60))
                action = c.action
                label = "BAY LINK PIVOT LEFT" if bay < 6 else "TURN 180"
                rig.until(lambda: label in c.action.label)
                rig.until(lambda: rig.command != (0, 0), "0000")
                self.assertEqual(rig.command, (-0.55, 0.55))
                if bay < 6:
                    self.assertEqual(action.second_side, "RIGHT")
                    rig.next_bay()
        rig.turnaround()
        self.assertEqual(c.stage, "SPUR_EXIT")
        self.assertEqual(rig.servo, [])

    def b1l_loading_4_return(self):
        rig = polarity_rig(2, 1, "S", free={"A": [], "B": ["Loading 4"]})
        begin(rig)
        for unused in range(3):
            rig.row("LEFT")
        rig.pivot_to("SPUR_IN")
        rig.line_end()
        rig.turnaround()
        rig.feed("1100")
        rig.feed("1111")
        rig.pivot_to("TO_REENTRY_CORNER")
        return rig

    def test_b1l_reenters_right_aisle_for_loading_4(self):
        rig = self.b1l_loading_4_return()
        c = rig.controller
        rig.row("RIGHT")
        self.assertIsNone(c.action)
        rig.feed("0001", core.SIDE_CONFIRMATIONS)
        self.assertEqual(c.action.side, "LEFT")
        rig.pivot_to("COUNT_OUTER_LOADING")
        rig.row("LEFT")
        self.assertIsNone(c.action)  # Loading 3, already occupied.
        self.assertEqual(c.branch.count, 1)
        rig.row("LEFT")
        self.assertEqual(c.action.side, "LEFT")
        self.assertTrue(c.pickup_commanded)
        self.assertEqual(c.destination, "Loading 4")

    def test_b1l_reentry_timeout_keeps_loading_4_free(self):
        rig = self.b1l_loading_4_return()
        c = rig.controller
        rig.feed("0001", core.SIDE_CONFIRMATIONS)
        rig.feed("0000", (c.action.axle_ms + core.PIVOT_STOP_MS) // core.POLL_MS + 2)
        self.assertEqual(rig.command, (-core.PIVOT_DUTY, core.PIVOT_DUTY))
        result = rig.feed("0000", c.action.timeout_ms // core.POLL_MS + 2)
        self.assertIn("Pivot LEFT timed out", result)
        self.assertEqual(rig.command, (0, 0))
        self.assertFalse(c.dropoff_commanded)
        self.assertEqual(rig.free["B"], ["Loading 4"])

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
    def test_hall_requires_post_turn_pair_and_accumulated_visible_travel(self):
        for index in range(len(pc.ROUTE_BASES)):
            with self.subTest(round=index):
                rig = polarity_rig(index, 1, "S")
                c = rig.controller
                begin(rig)
                for unused in range(1 if c.upper else 3):
                    rig.row(c.spur_side)
                turn = c.action
                self.assertEqual(c.next_stage, "SPUR_IN")
                rig.feed("0011", core.MARKER_CONFIRMATIONS + 1)
                self.assertIs(c.action, turn)
                self.assertIsNone(c.hall_reading)
                rig.pivot_to("SPUR_IN")
                started = c.stage_started
                self.assertEqual(started, rig.now)
                self.assertGreater(min(rig.command), 0)
                # An early loss cannot become an end by persisting past the boundary.
                rig.feed("1000", 600 // core.POLL_MS + 1)
                rig.feed("0011", core.MARKER_CONFIRMATIONS + 1)
                self.assertEqual(c.spur_visible_ms, 600)
                self.assertFalse(c.spur_pair_seen)
                self.assertIsNone(c.action)
                self.assertIsNone(c.hall_reading)
                self.assertEqual(rig.servo, [])
                rig.feed("1000", 200 // core.POLL_MS + 1)
                self.assertFalse(c.spur_end_armed)
                rig.feed("1100")
                rig.feed("0000", core.MARKER_CONFIRMATIONS - 1)
                self.assertIsNone(c.action)
                rig.feed("1001")  # A lit front resets the confirmation.
                rig.feed("0011", core.MARKER_CONFIRMATIONS - 1)
                self.assertIsNone(c.action)
                rig.feed("0011")
                self.assertIsInstance(c.action, pc._HallApproach)

    def test_empty_hall_back_continues_into_link_without_zero_output(self):
        rig = polarity_rig(0, 2, "N")
        begin(rig)
        for _ in range(3):
            rig.row("RIGHT")
        rig.pivot_to("SPUR_IN")
        rig.follow_spur()
        rig.feed("0000", core.MARKER_CONFIRMATIONS)
        rig.until(lambda: rig.command == (-0.60, -0.60), "0000")
        start = len(rig.commands)
        rig.until(lambda: isinstance(rig.controller.action, core._BayLink), "0000")
        link = rig.controller.action
        rig.feed("0000", link.reverse_ms // core.POLL_MS - 1)
        self.assertTrue(all((l, r) == (-0.60, -0.60) for _, l, r in rig.commands[start:]))
        rig.feed("0000")
        self.assertEqual(link.phase, "FIRST_PIVOT")
        self.assertEqual(rig.command, (0, 0))

    def test_recovery_spin_discards_prior_spur_travel(self):
        rig = polarity_rig(0, 1, "N")
        c = rig.controller
        c._stage("SPUR_IN", rig.now)
        rig.feed("1100", 45)
        rig.feed("1000")
        rig.feed("0000", 165)
        self.assertLess(rig.command[0], 0)
        rig.feed("1100", 45)
        rig.feed("0000", core.MARKER_CONFIRMATIONS)
        self.assertIsNone(c.action)
        rig.follow_spur()
        rig.feed("0000", core.MARKER_CONFIRMATIONS)
        self.assertIsInstance(c.action, pc._HallApproach)

    def test_bay_end_drives_in_reads_then_backs_up_the_same_time(self):
        rig = polarity_rig(2, 1, "S")
        c = rig.controller
        begin(rig)
        for unused in range(3):
            rig.row(c.spur_side)
        rig.pivot_to("SPUR_IN")
        rig.follow_spur()
        rig.feed("0000")
        self.assertLess(rig.diff_ms(rig.now, c.stage_started), 1290)
        self.assertEqual(c.end_samples, 1)
        rig.feed("0000", core.MARKER_CONFIRMATIONS - 1)
        self.assertIsInstance(c.action, pc._HallApproach)
        start = len(rig.commands)
        rig.until(lambda: not isinstance(c.action, pc._HallApproach), bits="0000")
        moves = [cmd[1:] for cmd in rig.commands[start:]]
        forward = sum(1 for m in moves if m == (0.65, 0.65))
        back = sum(1 for m in moves if m == (-0.60, -0.60))
        self.assertEqual(forward, back)
        self.assertGreaterEqual(forward, pc.HALL_APPROACH_MS // core.POLL_MS - 1)
        self.assertIn("SOUTH", " ".join(rig.messages))
        self.assertTrue(c.pickup_commanded)


class LoadedPickupTurnTests(unittest.TestCase):
    def upper_a_reversing(self, polarity):
        rig = polarity_rig(1, 1, polarity)
        begin(rig)
        rig.row("LEFT")
        rig.pivot_to("SPUR_IN")
        rig.line_end()
        rig.until(lambda: "AU REVERSE" in rig.controller.action.label)
        rig.feed("1100", 110)  # Pass the former one-second reverse.
        self.assertEqual(rig.command, (-0.60, -0.60))
        return rig

    def test_upper_a_loaded_exit_uses_either_side_and_advances_600_ms(self):
        for marker, polarity in (("1110", "N"), ("1101", "S"), ("1111", "N")):
            with self.subTest(marker=marker):
                rig = self.upper_a_reversing(polarity)
                rig.feed(marker)
                self.assertEqual(rig.command, (0, 0))
                rig.feed("1100")
                self.assertEqual(rig.command, (-0.60, -0.60))
                rig.feed(marker, core.MARKER_CONFIRMATIONS)
                self.assertEqual(rig.command, (0, 0))
                rig.feed("1100")
                started = rig.now
                rig.feed("1100", 600 // core.POLL_MS - 1)
                self.assertGreater(min(rig.command), 0)
                rig.feed("1100")
                self.assertEqual(rig.diff_ms(rig.now, started), 600)
                self.assertEqual(rig.command, (0, 0))
                rig.feed("0000", core.PIVOT_STOP_MS // core.POLL_MS + 1)
                self.assertLess(rig.command[0], 0)
                self.assertGreater(rig.command[1], 0)
                rig.pivot_to("TO_BOX_EDGE")
                self.assertIn("UP", [event[1] for event in rig.servo])

    def test_upper_a_missing_side_or_operator_stop_latches(self):
        for operator_stop in (True, False):
            rig = self.upper_a_reversing("N")
            if operator_stop:
                rig.controller.stop("Operator stop")
            else:
                rig.feed("1100", core.REVERSE_TIMEOUT_MS // core.POLL_MS)
                self.assertIn("reverse timed out", rig.controller.terminal)
            rig.feed("1111", 50)
            self.assertEqual(rig.command, (0, 0))
            self.assertIsNone(rig.controller.action)

    def test_all_four_routes_reverse_for_their_level_then_hold_pivot_until_the_final_pair(self):
        routes = (("N", (0.55, -0.55)), ("N", (-0.55, 0.55)),
                  ("S", (-0.55, 0.55)), ("S", (0.55, -0.55)))
        for index, (polarity, wheels) in enumerate(routes):
            if index == 1:  # A upper uses the side-marker reverse exit.
                continue
            with self.subTest(route=index):
                rig = polarity_rig(index, 1, polarity)
                c = rig.controller
                begin(rig)
                for unused in range(1 if c.upper else 3):
                    rig.row(c.spur_side)
                rig.pivot_to("SPUR_IN")
                rig.line_end()
                first_pickup_command = len(rig.commands)
                rig.until(lambda: "TURN 180" in c.action.label)
                reverse = [now for now, left, right in rig.commands[first_pickup_command:]
                           if (left, right) == (-0.60, -0.60)]
                expected_ms = (1700, 1000, 1700, 1000)[index]
                self.assertEqual(len(reverse), expected_ms // core.POLL_MS)
                self.assertEqual(rig.diff_ms(reverse[-1], reverse[0]) + core.POLL_MS, expected_ms)
                rig.feed("0011", core.PIVOT_STOP_MS // core.POLL_MS - 1)
                start = len(rig.commands)
                rig.feed("0011", core.PIVOT_MIN_MS // core.POLL_MS + 1)

                samples = 2
                for unused in range((1 if index == 0 else c.pickup_turn_contacts) - 1):
                    rig.feed("1110", samples)
                    rig.feed("0011", core.PIVOT_DARK_MS // core.POLL_MS + 1)
                rig.feed("1111", samples - 1)
                rig.feed("1011")  # An incomplete last pair must never pause rotation.
                rig.feed("1101", samples - 1)
                self.assertEqual({command[1:] for command in rig.commands[start:]}, {wheels})
                self.assertEqual(c.stage, "SPUR_IN")
                rig.feed("1101")
                self.assertEqual(c.stage, "SPUR_EXIT")
                self.assertEqual(rig.command, (0.65, 0.65))


class PickupAreaDutyTests(unittest.TestCase):
    def test_boost_starts_on_first_bay_turn_and_ends_when_back_on_the_aisle(self):
        for index, polarity in ((0, "N"), (1, "N"), (2, "S"), (3, "S")):
            with self.subTest(route=index):
                rig = polarity_rig(index, 1, polarity)
                c = rig.controller
                begin(rig)
                rig.feed("1100")
                approach = 0.80 if c.upper else 0.85
                self.assertEqual(rig.command, (approach, approach))
                for unused in range(1 if c.upper else 3):
                    rig.row(c.spur_side)
                self.assertEqual(rig.command, (0, 0))
                rig.feed("1100")
                self.assertEqual(rig.command, (0.65, 0.65))
                rig.pivot_to("SPUR_IN")
                self.assertEqual(rig.command, (0.65, 0.65))
                rig.line_end()
                if index == 1:
                    rig.upper_a_exit()
                else:
                    rig.turnaround()
                    rig.feed("1100")
                    rig.feed("1111")
                    rig.pivot_to("TO_BOX_EDGE" if c.upper else "COUNT_LOADING")
                self.assertEqual(rig.command, (0.60, 0.60))


class LineRecoveryTests(unittest.TestCase):
    def test_a2l_front_dropout_after_link_keeps_both_wheels_forward(self):
        rig = polarity_rig(0, 2, "N")
        c = rig.controller
        begin(rig)
        rig.visit(1)
        self.assertEqual((c.bay, c.stage), (2, "SPUR_IN"))

        prior_reading = c.hall_reading
        rig.feed("0100")
        first = len(rig.commands)
        rig.feed("0000", 2000 // core.POLL_MS - 2)
        self.assertTrue(all(left > 0 and right > 0 for unused, left, right in rig.commands[first:]))
        self.assertIsNone(c.action)
        self.assertIs(c.hall_reading, prior_reading)
        rig.follow_spur()
        rig.feed("0000", core.MARKER_CONFIRMATIONS)
        self.assertIsInstance(c.action, pc._HallApproach)

    def test_turn_to_reacquire_line_uses_opposite_wheels_at_equal_duty(self):
        for index in range(4):
            for visible_side, wheels in (("1000", (-0.55, 0.55)), ("0100", (0.55, -0.55))):
                with self.subTest(route=index, visible_side=visible_side):
                    rig = polarity_rig(index, 1, "N")
                    rig.controller._stage("COUNT_NEXT", rig.now)
                    rig.feed(visible_side, 3)
                    self.assertTrue(all(command > 0 for command in rig.command))
                    first = len(rig.commands)
                    rig.feed("0000", 3)
                    self.assertEqual({command[1:] for command in rig.commands[first:]}, {wheels})
                    rig.feed("1100")
                    self.assertTrue(all(command > 0 for command in rig.command))


class DropoffExitTests(unittest.TestCase):
    def ready_to_reverse(self, index, polarity):
        rig = polarity_rig(index, 2, polarity)
        c = rig.controller
        begin(rig)
        rig.visit(1)
        rig.visit(2, take=True)
        for unused in range(c._loading_branch_target()):
            rig.row(route_common.opposite(c.spur_side))
        rig.pivot_to("LOADING_FORWARD")
        rig.until(lambda: c.action is not None)
        rig.until(lambda: "REVERSE" in c.action.label)
        return rig

    def test_straight_reverse_until_either_side_starts_home_pivot(self):
        for index, polarity, side in ((0, "N", "RIGHT"), (2, "S", "LEFT")):
            for marker in ("0010", "0001", "0011"):
                with self.subTest(route=index, marker=marker):
                    rig = self.ready_to_reverse(index, polarity)
                    c = rig.controller
                    self.assertEqual(rig.servo[-1][1], "OPEN")
                    for pattern in ("1100", "1000", "0100", "0000"):
                        rig.feed(pattern, 10)
                        self.assertEqual(rig.command, (-0.60, -0.60))
                    rig.feed(marker, core.MARKER_CONFIRMATIONS - 1)
                    self.assertEqual(c.action.motion.label, "REVERSE")
                    rig.feed(marker)
                    self.assertEqual(c.action.motion.label, "PIVOT " + side)
                    turn = len(rig.commands)
                    rig.feed("0011", (core.PIVOT_STOP_MS + core.PIVOT_MIN_MS
                                     + core.PIVOT_DARK_MS) // core.POLL_MS + 2)
                    expected = (core.PIVOT_DUTY, -core.PIVOT_DUTY)
                    if side == "LEFT":
                        expected = expected[::-1]
                    self.assertEqual(rig.command, expected)
                    self.assertFalse(any(left > 0 and right > 0 for _, left, right in rig.commands[turn:]))
                    rig.feed("1100", core.PIVOT_CONFIRMATIONS)
                    self.assertEqual(c.stage, "TO_HOME_CORNER")
                    self.assertEqual(rig.command, (core.FOLLOW_DUTY, core.RIGHT_FOLLOW_DUTY))

    def test_reverse_without_a_side_marker_times_out_without_counting_a_dropoff(self):
        rig = self.ready_to_reverse(0, "N")
        rig.now += core.REVERSE_TIMEOUT_MS
        self.assertIn("reverse timed out", rig.feed("1100"))
        self.assertFalse(rig.controller.dropoff_commanded)
        self.assertEqual(rig.command, (0, 0))


class RampDutyTests(unittest.TestCase):
    def test_upper_racks_use_the_polarity_ramp_duty(self):
        for index, upper in ((0, False), (1, True), (2, False), (3, True)):
            rig = polarity_rig(index, 1, "N")
            if upper:
                self.assertEqual(rig.controller.profile["ramp_duty"], pc.POLARITY_RAMP_DUTY)


class PivotDutyTests(unittest.TestCase):
    def test_all_routes_use_fifty_five_percent_when_turning_into_first_spur(self):
        for index in range(4):
            with self.subTest(route=index):
                rig = polarity_rig(index, 1, "N")
                c = rig.controller
                begin(rig)
                for unused in range(1 if c.upper else 3):
                    rig.row(c.spur_side)
                start = len(rig.commands)
                rig.pivot_to("SPUR_IN")
                pivots = {cmd[1:] for cmd in rig.commands[start:] if cmd[1] * cmd[2] < 0}
                expected = (-0.55, 0.55) if c.spur_side == "LEFT" else (0.55, -0.55)
                self.assertEqual(pivots, {expected})


class PolarityMissionRig(MissionRig):
    def __init__(self, polarities):
        Rig.__init__(self)
        self.polarities = polarities
        self.mission = pc.PolarityMission(self, self, self, self.messages.append, hall=self)
        self.mission.start((1, 1, 1, 1))
        self.controller = self.mission.current

    def calibrate(self):
        self.baseline = 1.9
        return self.baseline

    def classify(self):
        polarity = self.polarities[self.mission.round_index] if self.controller.bay == 1 else None
        return polarity, {"N": 2.2, "S": 1.6, None: 1.9}[polarity]

    def line_end(self):
        super().line_end()
        self.until(lambda: not isinstance(self.controller.action, pc._HallApproach), bits="0000")

    def begin_current(self):
        if self.controller.stage == "AU1_LOCK":
            self.until(lambda: self.controller.stage == "COUNT_FIRST")
        else:
            super().begin_current()

    def visit_first_pickup(self, return_stage):
        c = self.controller
        for unused in range(1 if c.upper else 3):
            self.row(c.spur_side)
        self.pivot_to("SPUR_IN")
        self.line_end()
        if self.mission.round_index == 1:
            self.upper_a_exit()
            return
        self.turnaround()
        self.feed("1100")
        self.feed("1111")
        self.pivot_to(return_stage)

    def reset_to_next(self):
        previous = self.mission.round_index
        side = "LEFT" if self.controller.rack == "A" else "RIGHT"
        if self.mission.state != "RESET_HOME" or self.mission.reset.pivot.side != side:
            raise AssertionError("Home reset did not start on the delivery side")
        self.feed("1100", (core.HOME_RESET_AXLE_MS + core.PIVOT_STOP_MS) // core.POLL_MS)
        self.feed("0000", (core.PIVOT_MIN_MS + core.PIVOT_DARK_MS) // core.POLL_MS + 2)
        if previous == 0:
            self.until(lambda: self.mission.round_index == 1)
            return
        self.until(lambda: self.mission.reset.started is not None)
        self.feed("1111", core.HOME_RESET_CONFIRMATIONS)
        self.until(lambda: self.mission.round_index == previous + 1, "1111")


class PolarityMissionTests(unittest.TestCase):
    def setUp(self):
        self.addCleanup(setattr, core, "TURN_180_TIMEOUT_MS", core.TURN_180_TIMEOUT_MS)

    def test_a_lower_to_au1_drives_through_staggered_box_exit_then_turns(self):
        rig = PolarityMissionRig("NNSS")
        rig.begin_current()
        rig.visit_first_pickup("COUNT_LOADING")
        self.assertIsNone(loading_and_home(rig))
        self.assertEqual(rig.mission.state, "RESET_HOME")
        rig.feed("1100", (core.HOME_RESET_AXLE_MS + core.PIVOT_STOP_MS) // core.POLL_MS)
        rig.feed("0000", (core.PIVOT_MIN_MS + core.PIVOT_DARK_MS) // core.POLL_MS + 2)

        self.assertEqual(rig.mission.reverse_drive.last, (-0.55, 0.55))
        servo_commands = list(rig.servo)
        rig.feed("1100", core.PIVOT_CONFIRMATIONS)
        self.assertEqual(rig.mission.round_index, 1)
        self.assertEqual(rig.controller.stage, "AU1_LOCK")
        self.assertEqual(rig.command, (pc.POLARITY_RAMP_DUTY,) * 2)
        self.assertEqual(rig.servo, servo_commands)

        started = rig.now
        for _ in range(4):
            rig.row("LEFT")
            self.assertIsNone(rig.controller.action)
        rig.until(lambda: rig.diff_ms(rig.now, started) >= 4950)
        rig.feed("1111", 10)  # A crossing spanning the deadline must clear first.
        self.assertEqual(rig.controller.stage, "COUNT_FIRST")
        self.assertIsNone(rig.controller.action)
        rig.feed("1100", core.SIDE_CONFIRMATIONS)
        rig.feed("1111", core.SIDE_CONFIRMATIONS - 1)
        self.assertIsNone(rig.controller.action)
        rig.feed("1111")
        self.assertEqual(rig.controller.action.pivot.side, "LEFT")
        rig.pivot_to("SPUR_IN")
        self.assertEqual(rig.controller.slots[rig.controller.bay - 1], "A1U")
        rig.line_end()
        self.assertTrue(rig.controller.pickup_commanded)
        self.assertIn("Pick NORTH at A1U -> Loading 2", rig.messages)

    def replay_four_rounds(self, polarities, destinations, return_stages):
        rig = PolarityMissionRig(polarities)
        for index, (destination, stage) in enumerate(zip(destinations, return_stages)):
            c = rig.controller
            if index == 1:
                self.assertEqual(c.stage, "AU1_LOCK")
            rig.begin_current()
            if destination is None:
                for bay in range(1, 7):
                    rig.visit(bay)
                self.assertFalse(c.pickup_commanded)
            else:
                rig.visit_first_pickup(stage)
                self.assertEqual(c.destination, destination)
                self.assertIn(destination, rig.mission.free[c.delivery_side])

            if stage == "TO_CROSS_CORNER":
                rig.feed("0010" if c.home_corner == "LEFT" else "0001", core.SIDE_CONFIRMATIONS)
                rig.pivot_to("TO_OUTER_CORNER")
                result = finish_from_outer_corner(rig)
            else:
                if stage == "TO_REENTRY_CORNER":
                    rig.row("RIGHT")  # Pass Loading 3 on the way to the corner.
                    rig.feed("0001", core.SIDE_CONFIRMATIONS)
                    rig.pivot_to("COUNT_OUTER_LOADING")
                result = loading_and_home(rig)

            self.assertEqual(c.dropoff_commanded, destination is not None)
            if destination is not None:
                self.assertNotIn(destination, rig.mission.free[c.delivery_side])
                self.assertIn("Pivoting %s into %s" % (
                    c.outer_inward if stage != "COUNT_LOADING" else c.unload_side,
                    destination), rig.messages)
            self.assertEqual(rig.mission.completed_rounds, index + 1)
            if index < 3:
                self.assertIsNone(result)
                rig.reset_to_next()
        self.assertEqual(rig.command, (0, 0))
        self.assertEqual([line for line in rig.messages if line.startswith("Dropoff sequence complete")],
                         ["Dropoff sequence complete at " + area for area in destinations if area])
        return rig, result

    def test_all_balanced_polarity_orders_fill_four_distinct_loading_areas(self):
        for order, loadings in (("NNSS", (1, 2, 3, 4)), ("NSNS", (1, 3, 2, 4)),
                                ("NSSN", (1, 3, 4, 2)), ("SNNS", (3, 2, 1, 4)),
                                ("SNSN", (3, 2, 4, 1)), ("SSNN", (3, 4, 1, 2))):
            with self.subTest(polarities=order):
                stages = ("COUNT_LOADING" if order[0] == "N" else "TO_CROSS_CORNER",
                          "TO_BOX_EDGE",
                          "TO_CROSS_CORNER" if order[2] == "N" else
                          "TO_REENTRY_CORNER" if loadings[2] == 4 else "COUNT_LOADING",
                          "TO_BOX_EDGE")
                rig, result = self.replay_four_rounds(
                    order, tuple("Loading %d" % area for area in loadings), stages)
                self.assertEqual(rig.mission.free, {"A": [], "B": []})
                self.assertEqual(rig.mission.state, "DONE")
                self.assertIn("All four loading areas", result)

    def test_four_rounds_without_a_fourth_drop_report_incomplete(self):
        rig, result = self.replay_four_rounds(
            ("N", "S", "S", None), ("Loading 1", "Loading 3", "Loading 4", None),
            ("COUNT_LOADING", "TO_BOX_EDGE", "TO_REENTRY_CORNER", "TO_BOX_EDGE"))
        self.assertEqual(rig.mission.state, "STOPPED")
        self.assertFalse(rig.mission.route_complete)
        self.assertEqual(rig.mission.free, {"A": ["Loading 2"], "B": []})
        self.assertIn("Loading 2", result)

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
