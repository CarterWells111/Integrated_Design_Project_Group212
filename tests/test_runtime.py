"""Checks for the desktop entry point and control-loop shutdown."""

import subprocess
import sys
import unittest

from main import run
from mission import Mission
from test_mission import make_mission


class RuntimeTests(unittest.TestCase):
    def test_invalid_poll_interval_still_stops_an_active_mission(self):
        mission, nav, cargo, _, clock = make_mission()
        mission.tick(start=True)
        with self.assertRaises(ValueError):
            run(mission, None, clock, poll_ms=0)
        self.assertEqual(mission.state, Mission.STOPPED)
        self.assertEqual(nav.stop_calls, 1)
        self.assertEqual(cargo.stop_calls, 1)

    def test_default_entry_point_has_no_hardware_backend(self):
        result = subprocess.run([sys.executable, "main.py"], capture_output=True,
                                text=True, timeout=5)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("hardware execution is disabled", result.stdout)

    def test_simulation_demonstrates_two_deliveries_and_return(self):
        result = subprocess.run([sys.executable, "-m", "tools.simulate"],
                                capture_output=True, text=True, timeout=5)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("state=DONE deliveries=2", result.stdout)
        self.assertIn("SIMULATION ONLY", result.stdout)

    def test_button_read_exception_still_stops_navigation_and_cargo(self):
        class BrokenButtons:
            def read(self):
                raise OSError("synthetic button failure")

        mission, nav, cargo, _, clock = make_mission()
        with self.assertRaises(OSError):
            run(mission, BrokenButtons(), clock)
        self.assertEqual(mission.state, Mission.STOPPED)
        self.assertEqual(nav.stop_calls, 1)
        self.assertEqual(cargo.stop_calls, 1)

    def test_keyboard_interrupt_still_stops_navigation_and_cargo(self):
        class InterruptingButtons:
            def read(self):
                raise KeyboardInterrupt()

        mission, nav, cargo, _, clock = make_mission()
        with self.assertRaises(KeyboardInterrupt):
            run(mission, InterruptingButtons(), clock)
        self.assertEqual(mission.state, Mission.STOPPED)
        self.assertEqual(nav.stop_calls, 1)
        self.assertEqual(cargo.stop_calls, 1)


if __name__ == "__main__":
    unittest.main()
