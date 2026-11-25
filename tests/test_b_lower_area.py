"""BL first-left-entry area scan, pickup, unloading and home replay."""

import ast
from pathlib import Path
import runpy
import types
import unittest

from test_competition_routes import RouteRig, core
from tools.build_competition_routes import build_route


ROOT = Path(__file__).resolve().parents[1]


class BLowerAreaRig(RouteRig):
    def __init__(self, wrapped=False):
        self.module = types.SimpleNamespace(**runpy.run_path(
            str(ROOT / "Competition/b_lower_area_test.py")))
        RouteRig.__init__(self, self.module, wrapped=wrapped)
        self.controller = self.module.ENTRY_CONTROLLER(self, self, self, self.messages.append)

    def begin(self):
        self.controller.start((1, 1, 0, 0))
        self.feed("1100", 5)
        self.feed("1110", core.MARKER_CONFIRMATIONS)
        self.pivot_to("SPUR_IN")

    def scan_to_pickup(self):
        self.begin()
        for bay in range(1, 7):
            self.assert_bay(bay)
            self.feed("1100", 2)
            self.feed("1000")
            self.feed("0000", core.MARKER_CONFIRMATIONS)
            if bay < 6:
                self.next_bay()
        self.feed("0000")

    def assert_bay(self, bay):
        if self.controller.bay != bay or self.controller.stage != "SPUR_IN":
            raise AssertionError("Wrong BL area scan pose")


class BLowerAreaTests(unittest.TestCase):
    def reach_entry_trim(self, wrapped=False):
        rig = BLowerAreaRig(wrapped)
        rig.begin()
        rig.line_end()
        action = rig.controller.action
        rig.until(lambda: action.phase == "FIRST_PIVOT")
        rig.feed("0011", (core.PIVOT_STOP_MS + core.PIVOT_MIN_MS + core.PIVOT_DARK_MS)
                 // core.POLL_MS + 5)
        rig.until(lambda: action.phase == "ADVANCE", "1111", limit=20)
        rig.feed("1111", action.forward_ms // core.POLL_MS)
        rig.feed("0011", (core.PIVOT_STOP_MS + core.PIVOT_MIN_MS + core.PIVOT_DARK_MS)
                 // core.POLL_MS + 5)
        rig.until(lambda: action.phase == "ENTRY_TRIM", "1111", limit=20)
        return rig

    def test_bl_entry_trim_is_slow_right_until_stable_front_left_only(self):
        for wrapped in (False, True):
            rig = self.reach_entry_trim(wrapped)
            c, action = rig.controller, rig.controller.action
            self.assertEqual(c.bay, 1)
            self.assertEqual(c.next_bay, 2)
            for pattern in ("1111", "0000", "0111"):
                rig.feed(pattern, 4)
                self.assertEqual(action.phase, "ENTRY_TRIM")
                self.assertEqual(rig.command, (0.35, -0.35))
            rig.feed("1011", core.MARKER_CONFIRMATIONS - 1)
            self.assertEqual(rig.command, (0, 0))
            self.assertEqual(c.bay, 1)
            rig.feed("1111")
            self.assertEqual(rig.command, (0.35, -0.35))
            rig.feed("1000", core.MARKER_CONFIRMATIONS)
            self.assertIsNone(c.action)
            self.assertEqual(c.bay, 2)
            self.assertTrue(c.spur_entry_confirmed)
            self.assertTrue(all(value > 0 for value in rig.command))
            rig.feed("0000", core.MARKER_CONFIRMATIONS)
            self.assertEqual(c.action.phase, "REVERSE")
            self.assertEqual(c.next_bay, 3)

    def test_bl_entry_trim_has_no_timeout_even_past_stage_deadline(self):
        rig = self.reach_entry_trim()
        self.assertIsNone(rig.module.BAY_ENTRY_TRIM_TIMEOUT_MS)
        rig.feed("1111", (rig.controller.profile["leg_timeout_ms"] + 5000) // core.POLL_MS)
        self.assertIsNone(rig.controller.terminal)
        self.assertEqual(rig.controller.action.phase, "ENTRY_TRIM")
        self.assertEqual(rig.controller.bay, 1)
        self.assertEqual(rig.command, (0.35, -0.35))
        rig.feed("1000", core.MARKER_CONFIRMATIONS)
        self.assertIsNone(rig.controller.action)
        self.assertEqual(rig.controller.bay, 2)

    def test_bl_entry_trim_operator_stop_does_not_advance_bay(self):
        rig = self.reach_entry_trim()
        rig.controller.stop("Operator stop")
        rig.feed("1111", 500)
        self.assertIsNotNone(rig.controller.terminal)
        self.assertEqual(rig.command, (0, 0))
        self.assertEqual(rig.controller.bay, 1)
        self.assertIsNone(rig.controller.next_bay)
        rig.feed("1000", 10)
        self.assertEqual(rig.command, (0, 0))

    def test_trim_and_passed_branch_adjustment_are_bl_only(self):
        from Competition import a_upper_test, b_upper_test
        from test_competition import Rig
        rig = BLowerAreaRig()
        rig.controller.bay = 6
        self.assertEqual(rig.controller._loading_branch_target(), 6)
        for entry in (a_upper_test, b_upper_test):
            other = RouteRig(entry)
            self.assertNotIn("unload_branch_adjustment", other.controller.profile)
            self.assertNotIn("bay_entry_trim_duty", other.controller.profile)
            self.assertFalse(hasattr(other.controller._bay_link("RIGHT", other.now), "trim_duty"))
        other = Rig()
        self.assertFalse(hasattr(other.controller._bay_link("LEFT", other.now), "trim_duty"))

    def test_only_b5_connector_reverses_for_exactly_2800_ms(self):
        for wrapped in (False, True):
            rig = BLowerAreaRig(wrapped)
            rig.begin()
            for unused in range(4):
                rig.line_end()
                rig.next_bay()
            rig.line_end()
            action = rig.controller.action
            self.assertEqual(rig.controller.bay, 5)
            self.assertEqual(action.reverse_ms, 2800)
            rig.commands.clear()
            while rig.diff_ms(rig.now, action.started) < core.PIVOT_STOP_MS + 2800 - core.POLL_MS:
                rig.feed("0100")
                self.assertEqual(action.phase, "REVERSE")
            self.assertTrue(all(value < 0 for value in rig.command))
            first_reverse = next(now for now, left, right in rig.commands if left < 0 and right < 0)
            rig.feed("0100")
            self.assertEqual(action.phase, "FIRST_PIVOT")
            self.assertEqual(rig.diff_ms(rig.now, first_reverse), 2800)
            self.assertEqual(rig.controller.bay, 5)
        from Competition import a_upper_test, b_upper_test
        from test_competition import Rig
        rig = BLowerAreaRig()
        rig.controller.bay = 4
        self.assertEqual(rig.controller._bay_link("RIGHT", rig.now).reverse_ms, 2700)
        for entry in (a_upper_test, b_upper_test):
            other = RouteRig(entry)
            other.controller.bay = 5
            self.assertEqual(other.controller._bay_link("RIGHT", other.now).reverse_ms, 2700)
        other = Rig()
        other.controller.bay = 5
        self.assertEqual(other.controller._bay_link("LEFT", other.now).reverse_ms, 2700)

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
        rig.feed("0001", core.MARKER_CONFIRMATIONS)
        self.assertEqual(rig.command, (-core.REVERSE_DUTY, 0))
        rig.feed("0011", core.MARKER_CONFIRMATIONS)
        rig.feed("0011")
        self.assertIn("LEFT", rig.controller.action.label)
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

    def test_complete_area_scan_three_contact_return_loading3_and_home(self):
        for wrapped in (False, True):
            rig = BLowerAreaRig(wrapped)
            rig.scan_to_pickup()
            self.assertEqual([event[1] for event in rig.servo], ["CLOSE"])
            self.assertEqual(rig.command, (0, 0))
            rig.turnaround()
            self.assertTrue(any("front contact 3/3" in message for message in rig.messages))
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
