"""Check that live-style digital samples produce usable hand-push instructions."""

import unittest

from hardware_tests.manual_push import run_with_pins


class ManualPushTests(unittest.TestCase):
    def test_sensor_changes_and_turn_recovery_print_the_controller_commands(self):
        frames = iter((
            ("start", (1, 1, 1, 1)),
            ("", (1, 1, 1, 1)),
            ("m", (1, 0, 1, 0)),
            ("m", (1, 0, 0, 1)),
            ("m", (1, 1, 0, 0)),
            ("", (0, 1, 1, 0)),
            ("", (0, 1, 1, 0)),
            ("m", (1, 1, 0, 0)),  # Coast past the confirmed branch.
            ("", (1, 1, 0, 0)),
            ("m", (0, 1, 1, 0)),
            ("", (0, 1, 1, 0)),
            ("", (0, 1, 1, 0)),
            ("q", (0, 0, 0, 0)),
        ))
        levels = [0, 0, 0, 0]
        messages = []

        class Pin:
            def __init__(self, index):
                self.index = index

            def value(self):
                return levels[self.index]

        def read_line(prompt):
            label, sample = next(frames)
            levels[:] = sample
            return label

        mission = run_with_pins(tuple(Pin(i) for i in range(4)), read_line=read_line, output=messages.append)
        report = "\n".join(messages)
        self.assertIn("1111 | Left=+0.240 Right=+0.240 | PUSH STRAIGHT", report)
        self.assertIn("1010 | Left=+0.050 Right=+0.500 | STEER LEFT", report)
        self.assertIn("1001 | Left=+0.500 Right=+0.050 | STEER RIGHT", report)
        self.assertIn("1100 | Left=-0.120 Right=-0.120 | PUSH BACK", report)
        self.assertIn("0110 | Left=-0.300 Right=+0.300 | PIVOT LEFT", report)
        self.assertEqual(mission.state, "STOPPED")
        self.assertEqual(messages[-1], "Result: STOPPED | Left=+0.000 Right=+0.000 | STOP")
