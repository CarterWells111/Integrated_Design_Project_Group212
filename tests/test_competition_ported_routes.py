"""Validated AL manoeuvres mirrored through all additional modular/serial routes."""

import ast
from pathlib import Path
import runpy
import subprocess
import sys
import types
import unittest

from Competition import a_upper_test, b_lower_test, b_upper_test, route_common
from test_competition_routes import RouteRig
from tools.build_competition_routes import ROUTES, build_route


ROOT = Path(__file__).resolve().parents[1]
core = route_common.core
ENTRIES = tuple(zip(ROUTES, (a_upper_test, b_lower_test, b_upper_test)))


def bundle(route):
    return types.SimpleNamespace(**runpy.run_path(
        str(ROOT / "Competition" / (route + "_full_test.py"))))


class PortedRoutesTests(unittest.TestCase):
    def test_bl_delayed_first_tick_still_drives_full_600_ms_before_right_pivot(self):
        for bundled in (False, True):
            for wrapped in (False, True):
                rig = RouteRig(bundle("b_lower") if bundled else b_lower_test, wrapped=wrapped)
                rig.controller.start((1, 1, 1, 1))
                rig.now = (rig.now + 2000) % rig.PERIOD
                rig.feed("1111")
                started = rig.now
                self.assertEqual(rig.command, (core.FOLLOW_DUTY, core.RIGHT_FOLLOW_DUTY))
                rig.feed("1111", 600 // core.POLL_MS - 1)
                self.assertEqual(rig.command, (core.FOLLOW_DUTY, core.RIGHT_FOLLOW_DUTY))
                rig.feed("1111")
                self.assertEqual(rig.diff_ms(rig.now, started), 600)
                self.assertEqual(rig.command, (0, 0))
                self.assertIn("START PIVOT RIGHT", rig.controller.action.label)
                rig.feed("1111", core.PIVOT_STOP_MS // core.POLL_MS + 1)
                self.assertEqual(rig.command, (core.PIVOT_DUTY, -core.PIVOT_DUTY))

    def test_bl_stop_during_delayed_start_approach_prevents_right_pivot(self):
        for bundled in (False, True):
            rig = RouteRig(bundle("b_lower") if bundled else b_lower_test)
            rig.controller.start((1, 1, 1, 1))
            rig.now += 2000
            rig.feed("1111", 5)
            self.assertTrue(all(value > 0 for value in rig.command))
            rig.controller.stop("Operator stop")
            rig.feed("0000", 500)
            self.assertEqual(rig.command, (0, 0))
            self.assertIsNone(rig.controller.action)

    def enter_first_spur(self, rig):
        rig.begin()
        c = rig.controller
        for unused in range(1 if c.upper else 3):
            rig.row(c.spur_side)
        rig.pivot_to("SPUR_IN")

    def test_generated_routes_match_sources_and_use_only_board_libraries(self):
        for route, unused in ENTRIES:
            path = ROOT / "Competition" / (route + "_full_test.py")
            source = path.read_text(encoding="utf-8")
            self.assertEqual(source, build_route(route))
            for node in ast.walk(ast.parse(source)):
                if isinstance(node, ast.Import):
                    self.assertTrue(all(alias.name in ("time", "machine") for alias in node.names))
                elif isinstance(node, ast.ImportFrom):
                    self.assertEqual(node.module, "machine")
            module = bundle(route)
            self.assertEqual(module.START_PATTERN, (1, 1, 1, 1))
            self.assertIs(module.ENTRY_CONTROLLER, module.CompetitionController)
            self.assertIn(module.PROFILE["destination"], module.ROUTE_LABEL)

    def test_full_short_spur_routes_pickup_unload_and_home_modular_and_bundled(self):
        for route, modular in ENTRIES:
            for bundled in (False, True):
                for wrapped in (False, True):
                    with self.subTest(route=route, bundled=bundled, wrapped=wrapped):
                        rig = RouteRig(bundle(route) if bundled else modular, wrapped=wrapped)
                        self.enter_first_spur(rig)
                        c = rig.controller
                        for bay in range(1, 7):
                            self.assertEqual(c.bay, bay)
                            rig.feed("1100")
                            rig.feed("1000")
                            self.assertLess(c.spur_on_line_ms, core.PICKUP_SPUR_MIN_MS)
                            rig.feed("0000", core.MARKER_CONFIRMATIONS)
                            self.assertEqual(rig.command, (0, 0))
                            if bay < 6:
                                action = c.action
                                self.assertEqual(action.reverse_ms,
                                                 2800 if route == "b_lower" and bay == 5 else 2700)
                                self.assertEqual(action.forward_ms, 1200 + (bay - 1) * 100)
                                self.assertEqual(action.first_side, route_common.opposite(c.spur_side))
                                self.assertEqual(action.second_side, c.spur_side)
                                self.assertFalse(action.require_reverse_pair)
                                self.assertFalse(action.require_dark_advance)
                                self.assertFalse(action.require_clear_exit)
                                rig.next_bay()
                            else:
                                rig.feed("0000")
                                self.assertEqual([event[1] for event in rig.servo], ["CLOSE"])
                                self.assertEqual(rig.command, (0, 0))
                        rig.turnaround()
                        rig.feed("1111", 5)
                        self.assertIsNone(c.action)
                        rig.feed("1100", 3)
                        rig.feed("1110")
                        self.assertIsNone(c.action)
                        rig.feed("1101")
                        self.assertEqual(c.action.side, route_common.opposite(c.spur_side))
                        target = "COUNT_DOWN_ROWS" if c.upper else "COUNT_LOADING"
                        rig.pivot_to(target)
                        self.assertIn("route test complete", rig.loading_and_home())
                        self.assertEqual(rig.command, (0, 0))
                        self.assertTrue(c.route_complete)
                        self.assertTrue(c.dropoff_commanded)
                        self.assertEqual([event[1] for event in rig.servo], ["CLOSE", "UP", "DOWN", "OPEN"])
                        self.assertEqual([event[2] for event in rig.servo], [6, 6, 6, 6])

    def test_reverse_correction_is_physical_and_first_pivot_uses_profile_direction(self):
        for unused, entry in ENTRIES:
            rig = RouteRig(entry)
            self.enter_first_spur(rig)
            rig.line_end()
            action = rig.controller.action
            rig.feed("0100", core.PIVOT_STOP_MS // core.POLL_MS + 4)
            self.assertTrue(all(value < 0 for value in rig.command))
            self.assertLess(abs(rig.command[0]), abs(rig.command[1]))
            rig.until(lambda: action.phase == "FIRST_PIVOT", "0100")
            rig.feed("0011", core.PIVOT_STOP_MS // core.POLL_MS + 2)
            expected = ((-core.PIVOT_DUTY, core.PIVOT_DUTY) if action.first_side == "LEFT"
                        else (core.PIVOT_DUTY, -core.PIVOT_DUTY))
            self.assertEqual(rig.command, expected)

    def test_pickup_turn_uses_profile_count_ignores_sides_and_mirrors_power(self):
        for unused, entry in ENTRIES:
            rig = RouteRig(entry, test_pickup_bay=1)
            target = 3 if entry is b_lower_test else 4
            self.assertEqual(rig.controller.pickup_turn_contacts, target)
            self.enter_first_spur(rig)
            rig.line_end()
            rig.until(lambda: "TURN 180" in rig.controller.action.label)
            rig.feed("0011", (core.PIVOT_STOP_MS + core.PIVOT_MIN_MS) // core.POLL_MS + 3)
            for contact in range(1, target + 1):
                if contact > 1:
                    rig.feed("0011", core.PIVOT_DARK_MS // core.POLL_MS + 2)
                rig.feed("1111", route_common.lower.AL_PICKUP_TURN_CONFIRMATIONS)
                if contact < target:
                    self.assertNotEqual(rig.controller.stage, "SPUR_EXIT")
                    expected = ((core.PIVOT_DUTY, -core.PIVOT_DUTY)
                                if rig.controller.spur_side == "RIGHT" else
                                (-core.PIVOT_DUTY, core.PIVOT_DUTY))
                    self.assertEqual(rig.command, expected)
            self.assertEqual(rig.controller.stage, "SPUR_EXIT")
            self.assertTrue(all(value > 0 for value in rig.command))

    def test_pickup_turn_missing_profile_target_faults_and_stop_is_latched(self):
        for unused, entry in ENTRIES:
            rig = RouteRig(entry, test_pickup_bay=1)
            self.enter_first_spur(rig)
            rig.line_end()
            rig.until(lambda: "TURN 180" in rig.controller.action.label)
            rig.feed("0011", core.TURN_180_TIMEOUT_MS // core.POLL_MS + 30)
            self.assertIn("%d confirmed front contacts" % rig.controller.pickup_turn_contacts,
                          rig.controller.terminal)
            self.assertEqual(rig.command, (0, 0))
            rig.feed("1111", 100)
            self.assertEqual(rig.command, (0, 0))

    def test_rack_end_flicker_and_single_front_do_not_skip_confirmation(self):
        for unused, entry in ENTRIES:
            rig = RouteRig(entry)
            self.enter_first_spur(rig)
            rig.feed("0011", core.MARKER_CONFIRMATIONS - 1)
            self.assertIsNone(rig.controller.action)
            rig.feed("1011")
            rig.feed("0000", core.MARKER_CONFIRMATIONS - 1)
            self.assertIsNone(rig.controller.action)
            rig.feed("0000")
            self.assertEqual(rig.controller.action.phase, "REVERSE")

    def test_fresh_interpreter_imports_all_bundles_without_project_or_machine(self):
        script = '''
import runpy, sys, types
class BlockMachine(types.ModuleType):
    def __getattr__(self, name):
        raise AssertionError('Hardware touched on import: ' + name)
sys.modules['machine'] = BlockMachine('machine')
sys.path[:] = [value for value in sys.path if value and 'idp-group12' not in value]
for path in sys.argv[1:]:
    namespace = runpy.run_path(path)
    assert namespace['START_GRIPPER_OPEN_DEG'] == 175
    assert namespace['SENSOR_GPIOS'] == (20, 19, 21, 18)
    assert namespace['AL_PICKUP_TURN_CONTACTS'] == 4
print('All route bundle imports safe')
'''
        paths = [str(ROOT / "Competition" / (route + "_full_test.py")) for route in ROUTES]
        paths.append(str(ROOT / "Competition/b_lower_area_test.py"))
        result = subprocess.run([sys.executable, "-B", "-c", script] + paths,
                                capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


if __name__ == "__main__":
    unittest.main()
