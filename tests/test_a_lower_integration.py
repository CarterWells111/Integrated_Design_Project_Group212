"""Full AL entry reuses the rack-area settings without changing other routes."""

import ast
from pathlib import Path
import runpy
import types
import unittest

from Competition import a_lower_test as lower
from Competition import first_competition as core
from test_competition import Rig
from test_competition_routes import RouteRig
from test_loading_area_test import AreaRig
from tools.build_loading_area_test import build


ROOT = Path(__file__).resolve().parents[1]


class IntegratedLowerTests(unittest.TestCase):
    def test_a5_short_end_flicker_cannot_skip_confirmation(self):
        rig = AreaRig()
        rig.begin()
        for bay in range(1, 5):
            rig.visit(bay)
        self.assertEqual(rig.controller.bay, 5)
        rig.feed("1000")
        rig.feed("0000", core.MARKER_CONFIRMATIONS - 1)
        self.assertEqual(rig.command, (0, 0))
        self.assertIsNone(rig.controller.action)
        rig.feed("1100")
        rig.feed("0011", core.MARKER_CONFIRMATIONS - 1)
        self.assertIsNone(rig.controller.action)
        rig.feed("1011")
        self.assertIsNone(rig.controller.action)
        rig.feed("0000", core.MARKER_CONFIRMATIONS)
        self.assertEqual(rig.controller.action.phase, "REVERSE")
        self.assertEqual(rig.controller.next_bay, 6)
        self.assertEqual(rig.servo, [])

    def test_all_short_al_spurs_link_then_pickup_unload_and_home(self):
        for entry in ("modular", "full_bundle", "area_bundle"):
            for wrapped in (False, True):
                with self.subTest(entry=entry, wrapped=wrapped):
                    rig = AreaRig(wrapped) if entry == "area_bundle" else Rig(wrapped=wrapped)
                    if entry == "full_bundle":
                        module = runpy.run_path(str(ROOT / "Competition/a_lower_full_test.py"))
                        rig.controller = module["ENTRY_CONTROLLER"](rig, rig, rig, rig.messages.append)
                    rig.begin()
                    if entry != "area_bundle":
                        for unused in range(3):
                            rig.branch("RIGHT")
                        rig.pivot_to("SPUR_IN")
                    for bay in range(1, 6):
                        self.assertEqual(rig.controller.bay, bay)
                        rig.feed("1100", 1)
                        rig.feed("1000", 1)
                        self.assertLess(rig.controller.spur_on_line_ms, core.PICKUP_SPUR_MIN_MS)
                        rig.feed("0000", core.MARKER_CONFIRMATIONS)
                        self.assertEqual(rig.command, (0, 0))
                        self.assertIsNotNone(rig.controller.action)
                        self.assertEqual(rig.controller.action.phase, "REVERSE")
                        self.assertEqual(rig.controller.next_bay, bay + 1)
                        self.assertEqual(rig.servo, [])
                        rig.next_bay()
                    rig.feed("0000", core.MARKER_CONFIRMATIONS + 1)
                    self.assertEqual([event[1] for event in rig.servo], ["CLOSE"])
                    rig.turnaround()
                    rig.return_to_main()
                    self.assertIn("route test complete", rig.loading_and_home())

    def reach_a6(self):
        rig = Rig()
        rig.begin()
        for bay in range(1, 6):
            rig.visit(bay)
        return rig

    def test_a6_end_rejects_front_flicker_and_ignores_side_lights(self):
        rig = self.reach_a6()
        rig.feed("0000", core.MARKER_CONFIRMATIONS - 1)
        self.assertEqual(rig.command, (0, 0))
        self.assertFalse(rig.controller.pickup_commanded)
        rig.feed("1100")
        rig.feed("0011", core.MARKER_CONFIRMATIONS - 1)
        self.assertFalse(rig.controller.pickup_commanded)
        rig.feed("1011")
        self.assertFalse(rig.controller.pickup_commanded)
        rig.feed("0011", core.MARKER_CONFIRMATIONS)
        self.assertTrue(rig.controller.pickup_commanded)
        self.assertEqual(rig.command, (0, 0))

    def test_a6_close_wait_stop_and_servo_failure_prevent_reverse(self):
        for fail in (False, True):
            rig = self.reach_a6()
            rig.fail_on = "CLOSE" if fail else None
            rig.feed("0000", core.MARKER_CONFIRMATIONS)
            if fail:
                with self.assertRaises(OSError):
                    rig.feed("0000")
                self.assertIn("Controller error", rig.controller.terminal)
            else:
                rig.feed("0000", core.GRIPPER_WAIT_MS // core.POLL_MS - 1)
                self.assertEqual([event[1] for event in rig.servo], ["CLOSE"])
                self.assertEqual(rig.command, (0, 0))
                self.assertIsNone(rig.controller.action.action.motion)
                rig.controller.stop("Operator stop")
            rig.feed("0000", 600)
            self.assertEqual(rig.command, (0, 0))
            self.assertEqual([event[1] for event in rig.servo], ["CLOSE"])

    def test_short_a6_line_end_grips_before_any_further_forward_drive(self):
        for bundled in (False, True):
            for wrapped in (False, True):
                with self.subTest(bundled=bundled, wrapped=wrapped):
                    rig = Rig(wrapped=wrapped)
                    if bundled:
                        module = runpy.run_path(str(ROOT / "Competition/a_lower_full_test.py"))
                        rig.controller = module["ENTRY_CONTROLLER"](rig, rig, rig, rig.messages.append)
                    rig.begin()
                    for bay in range(1, 6):
                        rig.visit(bay)
                    self.assertEqual(rig.controller.bay, 6)
                    self.assertEqual(rig.controller.stage, "SPUR_IN")
                    rig.feed("1100", 5)
                    self.assertLess(rig.controller.spur_on_line_ms, core.PICKUP_SPUR_MIN_MS)
                    rig.feed("0000", core.MARKER_CONFIRMATIONS - 1)
                    self.assertEqual(rig.command, (0, 0))
                    self.assertFalse(rig.controller.pickup_commanded)
                    rig.feed("0000")
                    self.assertTrue(rig.controller.pickup_commanded)
                    rig.commands.clear()
                    rig.until(lambda: bool(rig.servo), "0000", limit=5)
                    self.assertEqual([event[1] for event in rig.servo], ["CLOSE"])
                    self.assertTrue(all(left == right == 0 for unused, left, right in rig.commands))
                    self.assertIsNone(rig.controller.terminal)
                    rig.turnaround()
                    self.assertEqual(rig.controller.stage, "SPUR_EXIT")
                    rig.return_to_main()
                    self.assertIn("route test complete", rig.loading_and_home())

    def test_full_bundle_matches_sources_and_uses_box_start_controller(self):
        path = ROOT / "Competition/a_lower_full_test.py"
        self.assertEqual(path.read_text(encoding="utf-8"), build(full_route=True))
        tree = ast.parse(path.read_text(encoding="utf-8"))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                self.assertTrue(all(alias.name in ("time", "machine") for alias in node.names))
            elif isinstance(node, ast.ImportFrom):
                self.assertEqual(node.module, "machine")
        module = types.SimpleNamespace(**runpy.run_path(str(path)))
        self.assertTrue(module.FULL_AL_ROUTE)
        self.assertEqual(module.START_PATTERN, (1, 1, 1, 1))
        self.assertIs(module.ENTRY_CONTROLLER, module.CompetitionController)
        for wrapped in (False, True):
            rig = Rig(wrapped=wrapped)
            rig.controller = module.ENTRY_CONTROLLER(rig, rig, rig, rig.messages.append)
            rig.begin()
            for bay in range(1, 7):
                rig.visit(bay, take=bay == 6)
            self.assertIn("route test complete", rig.loading_and_home())
            self.assertTrue(rig.controller.route_complete)
            self.assertEqual(rig.command, (0, 0))
            self.assertEqual([event[1] for event in rig.servo], ["CLOSE", "UP", "DOWN", "OPEN"])

    def test_full_al_and_area_test_have_identical_link_and_reverse_commands(self):
        full, area = Rig(), AreaRig()
        full.begin()
        for unused in range(3):
            full.branch("RIGHT")
        full.pivot_to("SPUR_IN")
        area.begin()
        self.assertIs(full.controller.reverse_drive.drive, full)
        self.assertIs(area.controller.reverse_drive.drive, area)
        for bay, duration in enumerate((1200, 1300, 1400, 1500, 1600), 1):
            for rig in (full, area):
                rig.line_end()
            full_action, area_action = full.controller.action, area.controller.action
            self.assertEqual(full_action.forward_ms, duration)
            self.assertEqual(area_action.forward_ms, duration)
            for pattern in ("0100", "1000", "0000"):
                for rig in (full, area):
                    rig.feed(pattern, 5)
                self.assertEqual(full.command, area.command)
            for rig in (full, area):
                rig.next_bay()
                self.assertEqual(rig.controller.bay, bay + 1)
            self.assertEqual(full.command, area.command)

    def test_other_routes_share_validated_al_policy_without_mutating_core_defaults(self):
        from Competition import a_upper_test, b_lower_test, b_upper_test
        self.assertEqual(core.BAY_LINK_REVERSE_MS, 2000)
        self.assertTrue(core.BAY_LINK_REQUIRE_REVERSE_PAIR)
        self.assertTrue(core.BAY_LINK_REQUIRE_DARK_ADVANCE)
        self.assertTrue(core.BAY_LINK_REQUIRE_CLEAR_EXIT)
        for entry in (a_upper_test, b_lower_test, b_upper_test):
            rig = RouteRig(entry)
            self.assertIs(rig.controller.reverse_drive.drive, rig)
            self.assertIs(rig.controller.drive, rig.controller.reverse_drive)
            rig.controller.stage = "SPUR_IN"
            rig.controller.bay = 1
            rig.controller._at_spur_end(rig.now)
            action = rig.controller.action
            self.assertEqual(action.reverse_ms, 2700)
            self.assertEqual(action.forward_ms, 1200)
            self.assertFalse(action.require_reverse_pair)
            self.assertFalse(action.require_dark_advance)
            self.assertFalse(action.require_clear_exit)

    def test_full_al_stop_during_corrected_reverse_is_latched(self):
        rig = Rig()
        rig.begin()
        for unused in range(3):
            rig.branch("RIGHT")
        rig.pivot_to("SPUR_IN")
        rig.line_end()
        rig.feed("0100", core.PIVOT_STOP_MS // core.POLL_MS + 4)
        self.assertLess(abs(rig.command[0]), abs(rig.command[1]))
        rig.controller.stop("Operator stop")
        rig.feed("1111", 500)
        self.assertEqual(rig.command, (0, 0))
        self.assertEqual(rig.controller.bay, 1)
        self.assertEqual(rig.servo, [])


if __name__ == "__main__":
    unittest.main()
