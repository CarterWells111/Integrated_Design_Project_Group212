"""BL first-left-entry area scan, pickup, unloading and home replay."""

import ast
from pathlib import Path
import runpy
import types
import unittest

from test_competition_routes import RouteRig, core
from test_polarity_competition import FakeADC, finish_from_outer_corner
from tools.build_competition_routes import build_route


ROOT = Path(__file__).resolve().parents[1]


class BLowerAreaRig(RouteRig):
    PIVOT_CLEAR_TICKS = ((core.PIVOT_STOP_MS + core.PIVOT_MIN_MS + core.PIVOT_DARK_MS)
                         // core.POLL_MS + 5)

    def __init__(self, wrapped=False, hall_adc=None):
        self.module = types.SimpleNamespace(**runpy.run_path(
            str(ROOT / "Competition/b_lower_area_test.py")))
        RouteRig.__init__(self, self.module, wrapped=wrapped)
        hall = self.module.HallSensor(hall_adc) if hall_adc is not None else None
        self.controller = self.module.ENTRY_CONTROLLER(
            self, self, self, self.messages.append, test_pickup_bay=6, hall=hall)

    def begin(self):
        self.controller.start((1, 1, 0, 0))
        self.feed("1100", 5)
        self.feed("1110", core.MARKER_CONFIRMATIONS)
        self.pivot_to("SPUR_IN")

    def advance_link_to(self, target):
        action = self.controller.action
        if target == "REVERSE":
            return
        self.until(lambda: action.phase == "FIRST_PIVOT")
        if target == "FIRST_PIVOT":
            return
        self.feed("0011", self.PIVOT_CLEAR_TICKS)
        self.feed("1111", core.TURN_FRONT_PAIR_CONFIRMATIONS)
        if target == "ADVANCE":
            return
        self.until(lambda: action.phase == "SECOND_PIVOT", "1111")

    def scan_to_pickup(self):
        self.begin()
        for bay in range(1, 7):
            self.assert_bay(bay)
            self.follow_spur()
            self.feed("1000")
            self.feed("0000", core.MARKER_CONFIRMATIONS)
            if bay < 6:
                self.next_bay()
        self.feed("0000")

    def assert_bay(self, bay):
        if self.controller.bay != bay or self.controller.stage != "SPUR_IN":
            raise AssertionError("Wrong BL area scan pose")


class BLowerAreaTests(unittest.TestCase):
    def reach_link_phase(self, phase, bay=1):
        rig = BLowerAreaRig()
        rig.begin()
        for _ in range(1, bay):
            rig.line_end()
            rig.next_bay()
        rig.line_end()
        rig.advance_link_to(phase)
        return rig

    def assert_front_changes_leave_reverse_straight(self, rig):
        rig.commands.clear()
        for bits in ("1100", "1011", "0011", "0100", "1111"):
            rig.feed(bits, 10)
        self.assertEqual({command[1:] for command in rig.commands}, {(-0.60, -0.60)})

    def test_link_reverses_straight_until_timer_then_starts_right_pivot(self):
        rig = self.reach_link_phase("REVERSE")
        action = rig.controller.action
        pause_ticks = core.PIVOT_STOP_MS // core.POLL_MS
        rig.feed("1100", pause_ticks)
        self.assert_front_changes_leave_reverse_straight(rig)

        remaining = core.PIVOT_STOP_MS + action.reverse_ms - rig.diff_ms(rig.now, action.started)
        rig.feed("1111", remaining // core.POLL_MS - 1)
        self.assertEqual(action.phase, "REVERSE")
        self.assertEqual(action.samples, 0)
        rig.feed("1111")
        self.assertEqual(action.phase, "FIRST_PIVOT")
        self.assertEqual(rig.command, (0, 0))
        rig.feed("1111", pause_ticks - 1)
        rig.feed("1001", core.BAY_LINK_CONFIRMATIONS + 1)
        self.assertEqual(action.phase, "FIRST_PIVOT")
        self.assertEqual(rig.command, (0.55, -0.55))

    def complete_hall_approach(self, rig):
        c = rig.controller
        action = c.action
        self.assertIsInstance(action, rig.module._HallApproach)
        approach_ticks = rig.module.HALL_APPROACH_MS // core.POLL_MS
        settle_ticks = rig.module.HALL_SETTLE_MS // core.POLL_MS

        rig.feed("0000", approach_ticks - 1)
        self.assertEqual(action.phase, "FORWARD")
        self.assertEqual(rig.command, (0.65, 0.65))
        rig.feed("0000", settle_ticks)
        self.assertEqual(action.phase, "SETTLE")
        self.assertEqual(rig.command, (0, 0))
        self.assertIsNone(c.hall_reading)

        rig.feed("0000", approach_ticks)
        self.assertEqual(action.phase, "BACK")
        self.assertIsNotNone(c.hall_reading)
        self.assertEqual(rig.command, (-0.60, -0.60))
        self.assertFalse(c.pickup_commanded)
        rig.feed("0000")
        self.assertIsNot(c.action, action)

    def test_hall_pickup_uses_main_destination_and_turn_evidence(self):
        for volts, destination in ((1.6, "Loading 3"), (2.2, "Loading 1")):
            with self.subTest(destination=destination):
                adc = FakeADC(1.9)
                rig = BLowerAreaRig(hall_adc=adc)
                c = rig.controller
                rig.begin()
                self.assertAlmostEqual(c.hall.baseline, 1.9, places=3)
                for bay in range(1, 4):
                    rig.assert_bay(bay)
                    rig.line_end()
                    self.complete_hall_approach(rig)
                    self.assertFalse(c.pickup_commanded)
                    rig.next_bay()
                rig.assert_bay(4)
                adc.volts = volts
                rig.line_end()
                self.complete_hall_approach(rig)
                self.assertTrue(c.pickup_commanded)
                self.assertEqual(c.destination, destination)
                rig.turnaround()
                self.assertTrue(any("front contact 4/4" in message for message in rig.messages))
                rig.feed("1100", 3)
                rig.feed("1111")
                self.assertEqual(c.action.side, "RIGHT")

                if destination == "Loading 3":
                    rig.pivot_to("COUNT_LOADING")
                    result = rig.loading_and_home()
                else:
                    rig.pivot_to("TO_CROSS_CORNER")
                    rig.feed("1101", core.SIDE_CONFIRMATIONS + 2)
                    self.assertIsNone(c.action)
                    rig.feed("1100", 160)  # A quiet stretch (1.5 s) before the corner counts.
                    rig.feed("0001", core.SIDE_CONFIRMATIONS - 1)
                    self.assertIsNone(c.action)
                    rig.feed("0001")
                    self.assertEqual(c.action.side, "RIGHT")
                    rig.pivot_to("TO_OUTER_CORNER")
                    self.assertEqual(c.rack, "A")
                    rig.feed("1110", 5)
                    self.assertEqual(c.stage, "TO_OUTER_CORNER")
                    self.assertIsNone(c.action)
                    result = finish_from_outer_corner(rig)
                self.assertIn("route test complete", result)
                self.assertEqual([event[1] for event in rig.servo], ["CLOSE", "UP", "DOWN", "OPEN"])

    def test_hall_empty_b6_does_not_trigger_the_test_pickup(self):
        rig = BLowerAreaRig(hall_adc=FakeADC(1.9))
        rig.begin()
        for bay in range(1, 7):
            rig.assert_bay(bay)
            rig.line_end()
            self.complete_hall_approach(rig)
            if bay < 6:
                rig.next_bay()
        self.assertFalse(rig.controller.pickup_commanded)
        self.assertEqual(rig.servo, [])
        self.assertIsInstance(rig.controller.action, rig.module.core._Turnaround)

    def test_b6_pickup_reverses_straight_before_counting_turn_contacts(self):
        rig = BLowerAreaRig()
        rig.scan_to_pickup()
        action = rig.controller.action
        rig.until(lambda: action.motion is not None)
        reverse = action.motion
        first_powered_tick = rig.now
        self.assertEqual(reverse.reverse_started, first_powered_tick)
        self.assert_front_changes_leave_reverse_straight(rig)

        remaining = 1700 - rig.diff_ms(rig.now, first_powered_tick)
        rig.feed("1111", remaining // core.POLL_MS - 1)
        self.assertIsNone(reverse.pivot)
        self.assertTrue(all(left < 0 and right < 0 for _, left, right in rig.commands))
        rig.feed("1111")
        self.assertEqual(rig.diff_ms(rig.now, first_powered_tick), 1700)
        self.assertEqual(reverse.pivot.contacts, 0)
        self.assertEqual(rig.command, (0, 0))

    def test_b6_loaded_turn_keeps_constant_power_until_the_fourth_front_pair(self):
        rig = BLowerAreaRig()
        rig.scan_to_pickup()
        action = rig.controller.action
        rig.until(lambda: "TURN 180" in action.label)
        pivot = action.motion.pivot
        confirmations = rig.module.AL_PICKUP_TURN_CONFIRMATIONS
        dark_ticks = core.PIVOT_DARK_MS // core.POLL_MS + 1
        rig.feed("0011", core.PIVOT_STOP_MS // core.POLL_MS - 1)
        rig.commands.clear()
        rig.feed("0011", core.PIVOT_MIN_MS // core.POLL_MS + 1)

        for contact in (1, 2, 3):
            rig.feed("1111", confirmations)
            self.assertEqual(pivot.contacts, contact)
            self.assertEqual(rig.command, (-0.55, 0.55))
            rig.feed("1100", confirmations)
            rig.feed("0010", confirmations)  # A brief blackout cannot rearm the turn.
            rig.feed("1011", dark_ticks)  # One front remaining on cannot rearm it either.
            rig.feed("1101", confirmations)
            self.assertEqual(pivot.contacts, contact)
            rig.feed("0011", dark_ticks)  # Both fronts clear, even with both sides lit.

        rig.feed("1111")
        rig.feed("1011")  # An unconfirmed fourth contact must not interrupt the pivot.
        rig.feed("1111", confirmations - 1)
        self.assertEqual(pivot.contacts, 3)
        self.assertIs(rig.controller.action, action)
        self.assertEqual({(left, right) for _, left, right in rig.commands},
                         {(-0.55, 0.55)})
        rig.feed("1111")
        self.assertEqual(pivot.contacts, 4)
        self.assertIsNone(rig.controller.action)
        self.assertEqual(rig.controller.stage, "SPUR_EXIT")
        self.assertEqual(rig.command, (0.65, 0.65))

    def test_b6_loaded_turn_keeps_spinning_until_the_timeout_with_no_fourth_contact(self):
        rig = BLowerAreaRig()
        rig.scan_to_pickup()
        action = rig.controller.action
        rig.until(lambda: "TURN 180" in action.label)
        pivot = action.motion.pivot
        confirmations = rig.module.AL_PICKUP_TURN_CONFIRMATIONS
        rig.feed("1111", core.PIVOT_STOP_MS // core.POLL_MS + confirmations)
        for _ in range(2):
            rig.feed("0011", core.PIVOT_DARK_MS // core.POLL_MS + 1)
            rig.feed("1111", confirmations)
        self.assertEqual(pivot.contacts, 3)

        remaining = core.PIVOT_STOP_MS + core.TURN_180_TIMEOUT_MS - rig.diff_ms(rig.now, pivot.started)
        rig.commands.clear()
        rig.feed("1111", remaining // core.POLL_MS - 1)
        self.assertEqual({(left, right) for _, left, right in rig.commands},
                         {(-0.55, 0.55)})
        self.assertEqual(pivot.contacts, 3)
        self.assertIn("timed out before 4 confirmed front contacts", rig.feed("1111"))
        self.assertEqual(rig.command, (0, 0))
        self.assertEqual(rig.controller.stage, "STOPPED")

    def test_all_five_links_use_mirrored_al_pivots_and_exact_travel_times(self):
        rig = BLowerAreaRig(wrapped=True)
        rig.begin()
        # The polarity layer mirrors A lower's extra 100 ms bay-link advance onto B lower.
        forward_ms = 800 + rig.module.A_LOWER_BAY_LINK_EXTRA_MS
        for bay in range(1, 6):
            with self.subTest(target=bay + 1):
                rig.line_end()
                action = rig.controller.action
                self.assertIs(type(action), rig.module.core._BayLink)
                self.assertEqual((action.first_side, action.second_side), ("RIGHT", "LEFT"))
                self.assertEqual(action.reverse_ms, 1800)
                self.assertEqual(action.forward_ms, forward_ms)
                self.assertIn("Direct bay link: B%dL -> B%dL | RIGHT then LEFT" % (bay, bay + 1),
                              rig.messages)
                rig.commands.clear()
                rig.advance_link_to("FIRST_PIVOT")
                first_reverse = next(now for now, left, right in rig.commands if left < 0 and right < 0)
                self.assertEqual(rig.diff_ms(rig.now, first_reverse), 1800)

                rig.feed("1111", rig.PIVOT_CLEAR_TICKS)
                self.assertEqual(action.phase, "FIRST_PIVOT")
                self.assertEqual(rig.command, (0.55, -0.55))
                rig.feed("0011", rig.PIVOT_CLEAR_TICKS)
                rig.feed("1011", core.BAY_LINK_CONFIRMATIONS)
                self.assertEqual(action.phase, "FIRST_PIVOT")
                rig.feed("1111", core.TURN_FRONT_PAIR_CONFIRMATIONS)
                self.assertEqual(action.phase, "ADVANCE")
                self.assertEqual(rig.command, (0.65, 0.65))

                start = rig.now
                patterns = ("0000", "1111", "1100", "0011", "0101")
                for tick in range(forward_ms // core.POLL_MS - 1):
                    rig.feed(patterns[tick % len(patterns)])
                    self.assertEqual(action.phase, "ADVANCE")
                    self.assertEqual(rig.command, (0.65, 0.65))
                rig.feed("1111")
                self.assertEqual(rig.diff_ms(rig.now, start), forward_ms)
                self.assertEqual(action.phase, "SECOND_PIVOT")
                self.assertEqual(rig.command, (0, 0))

                rig.feed("1111", rig.PIVOT_CLEAR_TICKS)
                self.assertEqual(rig.controller.bay, bay)
                self.assertEqual(rig.command, (-0.55, 0.55))
                rig.feed("0011", rig.PIVOT_CLEAR_TICKS)
                rig.feed("0111", core.BAY_LINK_CONFIRMATIONS)
                self.assertEqual(rig.controller.bay, bay)
                rig.feed("1111", core.TURN_FRONT_PAIR_CONFIRMATIONS - 1)
                self.assertEqual(rig.controller.bay, bay)
                rig.feed("1111")
                rig.assert_bay(bay + 1)
                self.assertIsNone(rig.controller.action)
                self.assertFalse(rig.controller.spur_end_armed)
        self.assertEqual(rig.controller.bay, 6)

    def test_missing_front_pair_times_out_and_latches_stop_on_both_pivots(self):
        for phase, side in (("FIRST_PIVOT", "RIGHT"), ("SECOND_PIVOT", "LEFT")):
            with self.subTest(phase=phase):
                rig = self.reach_link_phase(phase)
                rig.feed("0011", (core.PIVOT_STOP_MS + core.PIVOT_TIMEOUT_MS) // core.POLL_MS)
                self.assertEqual(rig.controller.terminal,
                                 "Pivot %s timed out without finding the line; stopped" % side)
                rig.feed("1111", 10)
                self.assertEqual(rig.controller.bay, 1)
                self.assertIsNone(rig.controller.next_bay)
                self.assertEqual(rig.command, (0, 0))

    def test_operator_stop_does_not_advance_bay_in_any_link_phase(self):
        for phase in ("REVERSE", "FIRST_PIVOT", "ADVANCE", "SECOND_PIVOT"):
            with self.subTest(phase=phase):
                rig = self.reach_link_phase(phase)
                self.assertEqual(rig.controller.action.phase, phase)
                rig.controller.stop("Operator stop")
                self.assertEqual(rig.feed("1111", 10), "Operator stop")
                self.assertEqual(rig.command, (0, 0))
                self.assertEqual(rig.controller.bay, 1)
                self.assertIsNone(rig.controller.next_bay)

    def test_area_and_modular_links_share_al_settings_and_keep_return_policy(self):
        from Competition import b_lower_test
        from test_competition import Rig

        area = BLowerAreaRig()
        modular = RouteRig(b_lower_test)
        al = Rig()
        for bay in range(1, 6):
            with self.subTest(bay=bay):
                al.controller.bay = bay
                reference = al.controller._bay_link("LEFT", al.now)
                for rig in (area, modular):
                    rig.controller.bay = bay
                    link = rig.controller._bay_link("RIGHT", rig.now)
                    self.assertEqual((link.first_side, link.second_side), ("RIGHT", "LEFT"))
                    self.assertEqual(link.reverse_ms, reference.reverse_ms)
                    extra = area.module.A_LOWER_BAY_LINK_EXTRA_MS if rig is area else 0
                    self.assertEqual(link.forward_ms, reference.forward_ms + extra)
                    self.assertEqual(link.require_reverse_pair, reference.require_reverse_pair)
                    self.assertEqual(link.require_dark_advance, reference.require_dark_advance)
                    self.assertEqual(link.require_clear_exit, reference.require_clear_exit)

        area.controller.bay = 6
        self.assertEqual(area.controller._loading_branch_target(), 6)
        self.assertEqual(area.controller.pickup_turn_contacts, area.module.AL_PICKUP_TURN_CONTACTS)
        self.assertEqual(modular.controller.pickup_turn_contacts, b_lower_test.PICKUP_TURN_CONTACTS)

    def test_right_branches_enter_loading3_release_and_mirror_exit(self):
        rig = BLowerAreaRig()
        rig.scan_to_pickup()
        rig.turnaround()
        rig.feed("1100", 3)
        rig.feed("1111")
        rig.pivot_to("COUNT_LOADING")
        self.assertEqual(rig.controller.unload_side, "RIGHT")
        for unused in range(3):
            rig.row("LEFT")
        self.assertEqual(rig.controller.branch.count, 0)
        self.assertIsNone(rig.controller.action)
        for branch in range(1, 6):
            rig.row("RIGHT")
            self.assertEqual(rig.controller.branch.count, branch)
            self.assertIsNone(rig.controller.action)
        self.assertNotIn("OPEN", [event[1] for event in rig.servo])
        rig.row("RIGHT")
        self.assertEqual(rig.controller.action.side, "RIGHT")
        self.assertEqual(rig.controller.next_stage, "LOADING_FORWARD")
        rig.pivot_to("LOADING_FORWARD")
        rig.until(lambda: rig.controller.action is not None)
        rig.until(lambda: "REVERSE" in rig.controller.action.label)
        self.assertEqual([event[1] for event in rig.servo], ["CLOSE", "UP", "DOWN", "OPEN"])
        rig.feed("1100", 2)
        rig.feed("0001", core.MARKER_CONFIRMATIONS + 1)
        self.assertEqual(rig.controller.action.label, "PIVOT LEFT")
        rig.pivot_to("TO_HOME_CORNER")
        rig.feed("0001", core.SIDE_CONFIRMATIONS)
        rig.pivot_to("TO_FINISH")
        rig.feed("1100", core.MARKER_CONFIRMATIONS)
        rig.feed("1111", core.MARKER_CONFIRMATIONS)
        self.assertIn("route test complete", rig.feed("1101", core.MARKER_CONFIRMATIONS))
        self.assertEqual(rig.command, (0, 0))

    def test_bundle_matches_sources_and_starts_before_b1_with_no_repository_imports(self):
        path = ROOT / "Competition/b_lower_area_test.py"
        source = path.read_text(encoding="utf-8")
        self.assertEqual(source, build_route("b_lower", area=True))
        for node in ast.walk(ast.parse(source)):
            if isinstance(node, ast.Import):
                self.assertTrue(all(alias.name in ("time", "machine") for alias in node.names))
            elif isinstance(node, ast.ImportFrom):
                self.assertEqual(node.module, "machine")
        rig = BLowerAreaRig()
        self.assertEqual(rig.module.START_PATTERN, (1, 1, 0, 0))
        self.assertIs(rig.module.ENTRY_CONTROLLER, rig.module.LoadingAreaController)

    def test_first_left_entry_ignores_right_only_and_filters_left_flicker(self):
        rig = BLowerAreaRig()
        rig.controller.start((1, 1, 0, 0))
        rig.feed("1101", 20)
        self.assertIsNone(rig.controller.action)
        rig.feed("1110", core.MARKER_CONFIRMATIONS - 1)
        rig.feed("1100")
        self.assertIsNone(rig.controller.action)
        rig.feed("1111", core.MARKER_CONFIRMATIONS)
        self.assertEqual(rig.controller.action.label, "PIVOT LEFT")
        self.assertEqual(rig.controller.next_stage, "SPUR_IN")
        self.assertEqual(rig.controller.bay, 1)

    def test_complete_area_scan_four_contact_return_loading3_and_home(self):
        for wrapped in (False, True):
            rig = BLowerAreaRig(wrapped)
            rig.scan_to_pickup()
            self.assertEqual([event[1] for event in rig.servo], ["CLOSE"])
            self.assertEqual(rig.command, (0, 0))
            rig.turnaround()
            self.assertTrue(any("front contact 4/4" in message for message in rig.messages))
            rig.feed("1111", 5)
            self.assertIsNone(rig.controller.action)
            rig.feed("1100", 3)
            rig.feed("1111")
            self.assertEqual(rig.controller.action.side, "RIGHT")
            rig.pivot_to("COUNT_LOADING")
            self.assertIn("route test complete", rig.loading_and_home())
            self.assertTrue(rig.controller.route_complete)
            self.assertTrue(rig.controller.dropoff_commanded)
            self.assertEqual(rig.controller.destination, "Loading 3")
            self.assertEqual(rig.command, (0, 0))
            self.assertEqual([event[1] for event in rig.servo], ["CLOSE", "UP", "DOWN", "OPEN"])
            self.assertTrue(any("branch 6/6" in message for message in rig.messages))

    def test_bad_start_missing_entry_and_invalid_input_stop(self):
        rig = BLowerAreaRig()
        self.assertIn("1100", rig.controller.start((1, 1, 1, 1)))
        self.assertEqual(rig.command, (0, 0))
        rig = BLowerAreaRig()
        rig.controller.start((1, 1, 0, 0))
        rig.feed("1100", rig.controller.profile["leg_timeout_ms"] // core.POLL_MS + 1)
        self.assertIn("entry not detected", rig.controller.terminal)
        self.assertEqual(rig.command, (0, 0))
        rig = BLowerAreaRig()
        rig.controller.start((1, 1, 0, 0))
        self.assertIn("Invalid", rig.controller.step((1, 2, 0, 0)))
        self.assertEqual(rig.command, (0, 0))

    def test_stop_during_close_wait_prevents_reverse_and_return(self):
        rig = BLowerAreaRig()
        rig.scan_to_pickup()
        rig.controller.stop("Operator stop")
        rig.feed("1111", 1000)
        self.assertEqual(rig.command, (0, 0))
        self.assertEqual([event[1] for event in rig.servo], ["CLOSE"])
        self.assertFalse(rig.controller.route_complete)


if __name__ == "__main__":
    unittest.main()
