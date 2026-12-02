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
                    self.assertTrue(all(alias.name in ("time", "machine", "os", "gc") for alias in node.names))
                elif isinstance(node, ast.ImportFrom):
                    self.assertEqual(node.module, "machine")
            module = bundle(route)
            self.assertEqual(module.START_PATTERN, (1, 1, 1, 1))
            if route == "a_upper":
                self.assertIs(module.ENTRY_CONTROLLER, module.UpperAHallTest)
            else:
                self.assertIs(module.ENTRY_CONTROLLER, module.CompetitionController)
            self.assertIn(module.PROFILE["destination"], module.ROUTE_LABEL)

    def test_upper_bundle_hall_pickups_and_empty_rack_match_joint_route(self):
        from test_polarity_competition import loading_and_home, polarity_rig

        au = bundle("a_upper")
        for bay, polarity in ((2, "S"), (6, "N"), (None, None)):
            runs = []
            for standalone in (False, True):
                rig = polarity_rig(1, bay, polarity)
                if standalone:
                    class ADC:
                        def read_u16(self):
                            volts = 1.9
                            if rig.controller.stage != "READY" and rig.controller.bay == bay:
                                volts = 2.2 if polarity == "N" else 1.6
                            return int(65535 * volts / 3.3)

                    rig.controller = au.ENTRY_CONTROLLER(rig, rig, rig, rig.messages.append,
                                                         hall=au.HallSensor(ADC()))
                    rig.controller.start((1, 1, 1, 1))

                    def line_end():
                        rig.follow_spur()
                        rig.feed("0000", core.MARKER_CONFIRMATIONS)
                        rig.until(lambda: not isinstance(rig.controller.action, au._HallApproach),
                                  bits="0000")
                    rig.line_end = line_end
                else:
                    rig.controller.start_from_ramp((1, 1, 1, 1))
                self.assertEqual(rig.controller.stage, "AU1_LOCK")
                rig.until(lambda: rig.controller.stage == "COUNT_FIRST")
                for n in range(1, (bay or 6) + (0 if bay is None else 1)):
                    rig.visit(n, take=(n == bay))
                if bay is None:
                    # Empty upper rack: reverse to the centre line, then turn to the ramp.
                    c = rig.controller
                    rig.line_end()
                    rig.until(lambda: c.action is not None and "AU REVERSE" in c.action.label)
                    rig.feed("1111", core.MARKER_CONFIRMATIONS)
                    rig.until(lambda: "PIVOT" in c.action.label)
                    rig.exit_pivot_to("COUNT_DOWN_ROWS")
                self.assertEqual(rig.controller.pickup_commanded, bay is not None)
                self.assertIn("route test complete", loading_and_home(rig))
                runs.append((rig.commands, rig.servo, rig.controller.destination))
            self.assertEqual(runs[0], runs[1])

    def test_full_spur_routes_pickup_unload_and_home_modular_and_bundled(self):
        for route, modular in ENTRIES:
            for bundled in (False, True):
                for wrapped in (False, True):
                    with self.subTest(route=route, bundled=bundled, wrapped=wrapped):
                        rig = RouteRig(bundle(route) if bundled else modular, wrapped=wrapped)
                        self.enter_first_spur(rig)
                        c = rig.controller
                        for bay in range(1, 7):
                            self.assertEqual(c.bay, bay)
                            rig.feed("0011", core.MARKER_CONFIRMATIONS)
                            self.assertIsNone(c.action)
                            rig.follow_spur()
                            rig.feed("1000")
                            rig.feed("0000", core.MARKER_CONFIRMATIONS)
                            self.assertEqual(rig.command, (0, 0))
                            if bay < 6:
                                action = c.action
                                self.assertEqual(action.reverse_ms, 1800)
                                self.assertEqual(action.forward_ms, 800)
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
                        if route == "a_upper":
                            rig.upper_a_exit()
                        else:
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

    def test_straight_reverse_and_first_pivot_use_profile_direction(self):
        for unused, entry in ENTRIES:
            rig = RouteRig(entry)
            self.enter_first_spur(rig)
            rig.line_end()
            action = rig.controller.action
            rig.feed("0100", core.PIVOT_STOP_MS // core.POLL_MS + 4)
            self.assertEqual(rig.command, (-0.60, -0.60))
            rig.until(lambda: action.phase == "FIRST_PIVOT", "0100")
            rig.feed("0011", core.PIVOT_STOP_MS // core.POLL_MS + 2)
            expected = (-0.55, 0.55) if action.first_side == "LEFT" else (0.55, -0.55)
            self.assertEqual(rig.command, expected)

    def test_pickup_turn_uses_profile_count_ignores_sides_and_mirrors_power(self):
        # B1L uses a fresh single front reading. B2L still uses the profile count.
        for entry, bay, target in ((b_lower_test, 2, 3), (b_upper_test, 1, 4)):
            rig = RouteRig(entry, test_pickup_bay=bay)
            self.assertEqual(rig.controller.pickup_turn_contacts, target)
            self.enter_first_spur(rig)
            rig.line_end()
            if bay == 2:
                rig.next_bay()
                rig.line_end()
            rig.until(lambda: "TURN 180" in rig.controller.action.label)
            rig.feed("0011", (core.PIVOT_STOP_MS + core.PIVOT_MIN_MS) // core.POLL_MS + 3)
            for contact in range(1, target + 1):
                if contact > 1:
                    rig.feed("0011", core.PIVOT_DARK_MS // core.POLL_MS + 2)
                rig.feed("1111", route_common.lower.AL_PICKUP_TURN_CONFIRMATIONS)
                if contact < target:
                    self.assertNotEqual(rig.controller.stage, "SPUR_EXIT")
                    expected = ((0.55, -0.55)
                                if rig.controller.spur_side == "RIGHT" else
                                (-0.55, 0.55))
                    self.assertEqual(rig.command, expected)
            self.assertEqual(rig.controller.stage, "SPUR_EXIT")
            self.assertTrue(all(value > 0 for value in rig.command))

    def test_pickup_turn_missing_front_feedback_faults_and_stop_is_latched(self):
        for entry, target in ((b_lower_test, 1), (b_upper_test, 4)):
            rig = RouteRig(entry, test_pickup_bay=1)
            self.enter_first_spur(rig)
            rig.line_end()
            rig.until(lambda: "TURN 180" in rig.controller.action.label)
            rig.feed("0011", core.TURN_180_TIMEOUT_MS // core.POLL_MS + 30)
            self.assertIn("%d confirmed front contacts" % target, rig.controller.terminal)
            self.assertEqual(rig.command, (0, 0))
            rig.feed("1111", 100)
            self.assertEqual(rig.command, (0, 0))

    def test_rack_end_flicker_and_single_front_do_not_skip_confirmation(self):
        for unused, entry in ENTRIES:
            rig = RouteRig(entry)
            self.enter_first_spur(rig)
            rig.follow_spur()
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
    assert namespace['START_GRIPPER_OPEN_DEG'] == 180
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
