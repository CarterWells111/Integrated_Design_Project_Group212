"""Standalone first-right-entry route and physical reverse steering checks."""

import ast
from pathlib import Path
import runpy
import subprocess
import sys
import types
import unittest

from tools.build_loading_area_test import build
from test_competition import Rig


ROOT = Path(__file__).resolve().parents[1]


def load_standalone():
    return types.SimpleNamespace(**runpy.run_path(str(ROOT / "Competition/loading_area_test.py")))


class AreaRig(Rig):
    def __init__(self, wrapped=False):
        Rig.__init__(self, wrapped=wrapped)
        self.module = load_standalone()
        self.controller = self.module.LoadingAreaController(self, self, self, self.messages.append)

    def begin(self):
        self.controller.start((1, 1, 0, 0))
        self.feed("1100", 5)
        self.feed("1101", self.module.ENTRY_CONFIRMATIONS)
        self.pivot_to("SPUR_IN")

    def visit(self, bay, take=False):
        if self.controller.stage != "SPUR_IN" or self.controller.bay != bay:
            raise AssertionError("Wrong standalone scan pose")
        self.line_end()
        if not take and bay < 6:
            self.next_bay()
            return
        self.turnaround()
        self.return_to_main()

    def next_bay(self):
        previous = self.controller.bay
        self.until(lambda: self.controller.action.phase == "FIRST_PIVOT")
        self.feed("0011", (self.module.PIVOT_STOP_MS + self.module.PIVOT_MIN_MS
                           + self.module.PIVOT_DARK_MS) // self.module.POLL_MS + 5)
        self.feed("1111", self.module.BAY_LINK_CONFIRMATIONS)
        self.until(lambda: self.controller.action.phase == "ADVANCE", "1111", limit=10)
        self.until(lambda: self.controller.action.phase == "SECOND_PIVOT", "1111")
        self.feed("0011", (self.module.PIVOT_STOP_MS + self.module.PIVOT_MIN_MS
                           + self.module.PIVOT_DARK_MS) // self.module.POLL_MS + 5)
        self.until(lambda: self.controller.action is None, "1111", limit=20)
        if self.controller.bay != previous + 1 or self.controller.stage != "SPUR_IN":
            raise AssertionError("Timed connector did not enter the next bay")


class StandaloneAreaTests(unittest.TestCase):
    def test_generated_file_matches_current_sources_and_has_no_project_imports(self):
        path = ROOT / "Competition/loading_area_test.py"
        self.assertEqual(path.read_text(encoding="utf-8"), build())
        tree = ast.parse(path.read_text(encoding="utf-8"))
        imports = [node for node in ast.walk(tree) if isinstance(node, (ast.Import, ast.ImportFrom))]
        for node in imports:
            if isinstance(node, ast.Import):
                self.assertTrue(all(alias.name in ("time", "machine") for alias in node.names))
            else:
                self.assertEqual(node.module, "machine")

    def test_complete_scan_loading1_home_and_clock_wrap(self):
        for wrapped in (False, True):
            rig = AreaRig(wrapped)
            rig.begin()
            for bay in range(1, 7):
                rig.visit(bay, take=bay == 6)
            self.assertIn("route test complete", rig.loading_and_home())
            self.assertEqual(rig.command, (0, 0))
            self.assertEqual([event[1] for event in rig.servo], ["CLOSE", "UP", "DOWN", "OPEN"])
            self.assertEqual(sum(message.startswith("Direct bay link:") for message in rig.messages), 5)

    def test_short_a6_pickup_reverse_unload_and_home_from_area_entry(self):
        for wrapped in (False, True):
            for end_pattern in ("0000", "0011"):
                rig = AreaRig(wrapped)
                rig.begin()
                for bay in range(1, 6):
                    rig.visit(bay)
                self.assertEqual(rig.controller.bay, 6)
                self.assertTrue(rig.controller.spur_entry_confirmed)
                rig.feed("1100", 5)
                self.assertLess(rig.controller.spur_on_line_ms, rig.module.PICKUP_SPUR_MIN_MS)
                rig.feed(end_pattern, rig.module.MARKER_CONFIRMATIONS)
                self.assertTrue(rig.controller.pickup_commanded)
                self.assertEqual(rig.command, (0, 0))
                rig.commands.clear()
                rig.feed(end_pattern)
                self.assertEqual([event[1] for event in rig.servo], ["CLOSE"])
                self.assertTrue(all(left == right == 0 for unused, left, right in rig.commands))
                rig.turnaround()
                self.assertTrue(any(left < 0 and right < 0
                                    for unused, left, right in rig.commands))
                rig.return_to_main()
                self.assertIn("route test complete", rig.loading_and_home())
                self.assertTrue(rig.controller.dropoff_commanded)
                self.assertTrue(rig.controller.route_complete)
                self.assertEqual(rig.command, (0, 0))
                self.assertEqual([event[1] for event in rig.servo], ["CLOSE", "UP", "DOWN", "OPEN"])
                self.assertEqual([event[2] for event in rig.servo], [6, 6, 6, 6])

    def test_area_entry_stop_during_a6_close_wait_prevents_return(self):
        rig = AreaRig()
        rig.begin()
        for bay in range(1, 6):
            rig.visit(bay)
        rig.feed("0000", rig.module.MARKER_CONFIRMATIONS + 1)
        self.assertEqual([event[1] for event in rig.servo], ["CLOSE"])
        self.assertEqual(rig.command, (0, 0))
        rig.controller.stop("Operator stop")
        rig.feed("1111", 1000)
        self.assertEqual(rig.command, (0, 0))
        self.assertEqual([event[1] for event in rig.servo], ["CLOSE"])
        self.assertFalse(rig.controller.route_complete)

    def test_right_entry_ignores_left_only_and_requires_stable_right(self):
        rig = AreaRig()
        rig.controller.start((1, 1, 0, 0))
        rig.feed("1110", 10)
        self.assertIsNone(rig.controller.action)
        rig.feed("1101", rig.module.ENTRY_CONFIRMATIONS - 1)
        rig.feed("1100")
        self.assertIsNone(rig.controller.action)
        rig.feed("1111", rig.module.ENTRY_CONFIRMATIONS)
        self.assertIsNotNone(rig.controller.action)
        self.assertEqual(rig.controller.next_stage, "SPUR_IN")
        self.assertEqual(rig.controller.bay, 1)

    def test_wrong_start_and_missing_right_entry_stop(self):
        rig = AreaRig()
        self.assertIn("1100", rig.controller.start((1, 1, 1, 1)))
        self.assertEqual(rig.command, (0, 0))
        rig = AreaRig()
        rig.controller.start((1, 1, 0, 0))
        rig.feed("1100", rig.module.ENTRY_TIMEOUT_MS // rig.module.POLL_MS + 1)
        self.assertIn("entry not detected", rig.controller.terminal)
        self.assertEqual(rig.command, (0, 0))

    def test_reverse_power_bias_is_opposite_to_forward_bias(self):
        module = load_standalone()
        raw = Rig()
        drive = module._ReverseSteeringDrive(raw)
        drive.pattern = (0, 1, 0, 0)
        drive.write(-0.5, -0.5)
        self.assertAlmostEqual(raw.command[0], -0.46)
        self.assertAlmostEqual(raw.command[1], -0.54)
        self.assertLess(abs(raw.command[0]), abs(raw.command[1]))
        drive.pattern = (1, 0, 0, 0)
        for unused in range(6):
            drive.write(-0.5, -0.5)
        self.assertGreater(abs(raw.command[0]), abs(raw.command[1]))
        self.assertTrue(all(value < 0 for value in raw.command))

    def test_reverse_fades_when_centred_and_never_commands_forward(self):
        module = load_standalone()
        raw = Rig()
        drive = module._ReverseSteeringDrive(raw)
        drive.pattern = (0, 1, 0, 0)
        for unused in range(10):
            drive.write(-0.1, -0.1)
            self.assertTrue(all(-1 <= value <= 0 for value in raw.command))
        drive.pattern = (1, 1, 0, 0)
        for unused in range(10):
            drive.write(-0.5, -0.5)
        self.assertEqual(raw.command, (-0.5, -0.5))

    def test_forward_pivot_and_independent_wheel_stops_are_unchanged(self):
        module = load_standalone()
        raw = Rig()
        drive = module._ReverseSteeringDrive(raw)
        drive.pattern = (0, 1, 0, 0)
        for commands in ((0.7, 0.5), (-0.5, 0.5), (0.5, -0.5), (0, -0.5), (-0.5, 0)):
            drive.write(*commands)
            self.assertEqual(raw.command, commands)

    def test_real_connector_reverse_uses_corrected_physical_wheel_commands(self):
        rig = AreaRig()
        rig.begin()
        rig.line_end()
        rig.feed("0100", rig.module.PIVOT_STOP_MS // rig.module.POLL_MS + 4)
        self.assertEqual(rig.controller.action.phase, "REVERSE")
        self.assertLess(abs(rig.command[0]), abs(rig.command[1]))
        self.assertTrue(all(command < 0 for command in rig.command))

    def test_stop_during_reverse_is_latched(self):
        rig = AreaRig()
        rig.begin()
        rig.line_end()
        rig.feed("0100", rig.module.PIVOT_STOP_MS // rig.module.POLL_MS + 4)
        rig.controller.stop("Operator stop")
        rig.feed("1100", 500)
        self.assertEqual(rig.command, (0, 0))
        self.assertEqual(rig.controller.bay, 1)
        self.assertEqual(rig.servo, [])

    def test_2700_ms_reverse_turns_without_a_stable_front_pair(self):
        for wrapped in (False, True):
            for pattern in ("0000", "1000", "0100", "1111"):
                with self.subTest(wrapped=wrapped, pattern=pattern):
                    rig = AreaRig(wrapped)
                    rig.begin()
                    rig.line_end()
                    action = rig.controller.action
                    duration = rig.module.PIVOT_STOP_MS + 2700
                    self.assertEqual(rig.module.AL_BAY_LINK_REVERSE_MS, 2700)
                    while rig.diff_ms(rig.now, action.started) < duration - rig.module.POLL_MS:
                        rig.feed(pattern)
                        self.assertEqual(action.phase, "REVERSE")
                    self.assertTrue(all(value < 0 for value in rig.command))
                    if pattern == "1000":
                        self.assertGreater(abs(rig.command[0]), abs(rig.command[1]))
                    elif pattern == "0100":
                        self.assertLess(abs(rig.command[0]), abs(rig.command[1]))
                    rig.feed(pattern)
                    self.assertEqual(action.phase, "FIRST_PIVOT")
                    self.assertIsNone(rig.controller.terminal)
                    self.assertEqual(rig.controller.bay, 1)
                    rig.feed("0000", (rig.module.PIVOT_STOP_MS + rig.module.POLL_MS)
                             // rig.module.POLL_MS)
                    self.assertLess(rig.command[0], 0)
                    self.assertGreater(rig.command[1], 0)
                    self.assertEqual(action.phase, "FIRST_PIVOT")

    def test_stop_at_timed_reverse_boundary_prevents_pivot(self):
        rig = AreaRig()
        rig.begin()
        rig.line_end()
        action = rig.controller.action
        while rig.diff_ms(rig.now, action.started) < (
                rig.module.PIVOT_STOP_MS + 2700 - rig.module.POLL_MS):
            rig.feed("0100")
        rig.controller.stop("Operator stop")
        rig.feed("0000", 500)
        self.assertEqual(rig.command, (0, 0))
        self.assertEqual(action.phase, "REVERSE")
        self.assertEqual(rig.controller.bay, 1)

    def connector_advance(self):
        rig = AreaRig()
        rig.begin()
        rig.line_end()
        rig.until(lambda: rig.controller.action.phase == "FIRST_PIVOT")
        rig.feed("0011", (rig.module.PIVOT_STOP_MS + rig.module.PIVOT_MIN_MS
                           + rig.module.PIVOT_DARK_MS) // rig.module.POLL_MS + 5)
        rig.feed("1011", 10)
        self.assertEqual(rig.controller.action.phase, "FIRST_PIVOT")
        rig.until(lambda: rig.controller.action.phase == "ADVANCE", "1111", limit=20)
        return rig

    def test_first_1200_ms_advance_then_right_pivot_without_forward_approach(self):
        for pattern in ("1111", "1100", "0000"):
            rig = self.connector_advance()
            action = rig.controller.action
            started = rig.now
            rig.feed(pattern, 1200 // rig.module.POLL_MS - 1)
            self.assertEqual(action.phase, "ADVANCE")
            self.assertTrue(all(value > 0 for value in rig.command))
            rig.feed(pattern)
            self.assertEqual(rig.diff_ms(rig.now, started), 1200)
            self.assertEqual(action.phase, "SECOND_PIVOT")
            self.assertEqual(rig.command, (0, 0))
            self.assertEqual(action.pivot.pivot.side, "RIGHT")
            self.assertEqual(action.pivot.pivot.axle_ms, 0)
            rig.commands.clear()
            rig.feed("1111", (rig.module.PIVOT_STOP_MS + rig.module.PIVOT_MIN_MS)
                     // rig.module.POLL_MS + 5)
            self.assertEqual(action.phase, "SECOND_PIVOT")
            self.assertTrue(all(not (left > 0 and right > 0)
                                for unused, left, right in rig.commands))
            self.assertGreater(rig.command[0], 0)
            self.assertLess(rig.command[1], 0)
            rig.feed("0011", rig.module.PIVOT_DARK_MS // rig.module.POLL_MS + 2)
            rig.feed("1011", 2)
            self.assertIsNotNone(rig.controller.action)
            rig.until(lambda: rig.controller.action is None, "1111", limit=20)
            self.assertEqual(rig.controller.bay, 2)
            self.assertEqual(rig.controller.stage, "SPUR_IN")
            self.assertTrue(all(value > 0 for value in rig.command))
            rig.line_end()
            self.assertEqual(rig.controller.next_bay, 3)

    def test_stop_during_timed_advance_prevents_right_pivot(self):
        rig = self.connector_advance()
        rig.feed("1111", 5)
        rig.controller.stop("Operator stop")
        rig.feed("1111", 100)
        self.assertEqual(rig.command, (0, 0))
        self.assertEqual(rig.controller.bay, 1)

    def test_all_five_link_advances_increase_by_100_ms(self):
        for wrapped in (False, True):
            rig = AreaRig(wrapped)
            rig.begin()
            for bay, duration in enumerate((1200, 1300, 1400, 1500, 1600), 1):
                rig.line_end()
                action = rig.controller.action
                self.assertEqual(action.forward_ms, duration)
                rig.until(lambda: action.phase == "FIRST_PIVOT")
                rig.feed("0011", (rig.module.PIVOT_STOP_MS + rig.module.PIVOT_MIN_MS
                                   + rig.module.PIVOT_DARK_MS) // rig.module.POLL_MS + 5)
                rig.until(lambda: action.phase == "ADVANCE", "1111", limit=20)
                started = rig.now
                rig.feed("1111", duration // rig.module.POLL_MS - 1)
                self.assertEqual(action.phase, "ADVANCE")
                rig.feed("1111")
                self.assertEqual(rig.diff_ms(rig.now, started), duration)
                self.assertEqual(action.phase, "SECOND_PIVOT")
                self.assertEqual(rig.controller.bay, bay)
                rig.feed("0011", (rig.module.PIVOT_STOP_MS + rig.module.PIVOT_MIN_MS
                                   + rig.module.PIVOT_DARK_MS) // rig.module.POLL_MS + 5)
                rig.until(lambda: rig.controller.action is None, "1111", limit=20)
                self.assertEqual(rig.controller.bay, bay + 1)
            rig.line_end()
            self.assertTrue(rig.controller.pickup_commanded)
            fresh = AreaRig()
            fresh.begin()
            fresh.line_end()
            self.assertEqual(fresh.controller.action.forward_ms, 1200)

    def test_per_link_duration_is_validated(self):
        module = load_standalone()
        for duration in (0, -1, True, 1.2, module.BAY_LINK_FORWARD_TIMEOUT_MS):
            with self.assertRaises(ValueError):
                module._BayLink("LEFT", 0, forward_ms=duration)

    def test_invalid_live_input_is_stopped(self):
        rig = AreaRig()
        rig.controller.start((1, 1, 0, 0))
        self.assertIn("Invalid", rig.controller.step((1, 2, 0, 0)))
        self.assertEqual(rig.command, (0, 0))

    def test_file_import_does_not_touch_machine_even_without_project_on_path(self):
        script = """
import runpy, sys, types
from pathlib import Path
path = Path(sys.argv[1]).resolve()
class BlockMachine(types.ModuleType):
    def __getattr__(self, name):
        raise AssertionError('Hardware touched at import: ' + name)
sys.modules['machine'] = BlockMachine('machine')
sys.path[:] = [value for value in sys.path if value and 'idp-group12' not in value]
namespace = runpy.run_path(str(path))
assert namespace['START_GRIPPER_OPEN_DEG'] == 175
assert namespace['SENSOR_GPIOS'] == (20,19,21,18)
print('Standalone import safe')
"""
        result = subprocess.run([sys.executable, "-B", "-c", script,
                                 str(ROOT / "Competition/loading_area_test.py")],
                                capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


if __name__ == "__main__":
    unittest.main()
