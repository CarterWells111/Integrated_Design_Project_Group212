"""Exercise the standalone servo prompt using fake PWM, without board access."""

from pathlib import Path
import runpy
import unittest


SCRIPT = Path(__file__).resolve().parents[1] / "gripper_test_1123" / "servo_manual_test.py"
manual = runpy.run_path(str(SCRIPT))


class FakePWM:
    def __init__(self):
        self.duties = []
        self.frequency = None
        self.closed = False

    def freq(self, frequency):
        self.frequency = frequency

    def duty_u16(self, duty):
        self.duties.append(duty)

    def deinit(self):
        self.closed = True


class ServoManualTests(unittest.TestCase):
    def setUp(self):
        self.pwm = FakePWM()
        self.sleeps = []
        self.messages = []
        self.servo = manual["ManualServo"](self.pwm, self.sleeps.append, self.messages.append)

    def prompt(self, commands):
        pending = iter(commands)
        def read(_):
            value = next(pending)
            if isinstance(value, BaseException):
                raise value
            return value
        manual["interactive"](self.servo, read, self.messages.append)

    def test_initialisation_never_moves_the_servo(self):
        self.assertEqual(self.pwm.frequency, 50)
        self.assertEqual(self.pwm.duties, [0])
        self.assertIsNone(self.servo.angle)

    def test_bench_angle_mapping_and_unknown_first_position(self):
        for angle, duty in ((0, 1638), (135, 4915), (270, 8191)):
            with self.subTest(angle=angle):
                self.servo.release()
                self.servo.move_to(angle)
                self.assertEqual(self.pwm.duties[-1], duty)
        self.assertTrue(any("Position unknown" in line for line in self.messages))

    def test_subsequent_moves_use_small_steps_in_both_directions(self):
        self.servo.move_to(135)
        self.servo.move_to(140)
        self.assertEqual(self.servo.angle, 140)
        self.assertEqual(self.sleeps, [20, 20, 20])
        duties = self.pwm.duties[-3:]
        self.assertEqual(duties, sorted(duties))
        self.servo.move_to(135)
        self.assertEqual(self.servo.angle, 135)
        self.assertEqual(self.pwm.duties[-3:], sorted(self.pwm.duties[-3:], reverse=True))

    def test_invalid_values_do_not_change_pwm(self):
        for value in (True, None, "135", float("nan"), float("inf"), -float("inf"), -1, 271):
            with self.subTest(value=value):
                before = list(self.pwm.duties)
                with self.assertRaises(ValueError):
                    self.servo.move_to(value)
                self.assertEqual(self.pwm.duties, before)

    def test_pulse_and_session_limits_reject_out_of_range_commands(self):
        self.servo.set_limits(100, 150)
        self.assertEqual(self.pwm.duties, [0])
        self.servo.move_pulse(1500)
        self.assertEqual(self.servo.angle, 135)
        for pulse in (499, 2501, float("nan"), True, 500):
            with self.subTest(pulse=pulse):
                before = list(self.pwm.duties)
                with self.assertRaises(ValueError):
                    self.servo.move_pulse(pulse)
                self.assertEqual(self.pwm.duties, before)
        for lo, hi in ((-1, 50), (50, 50), (100, 271), (float("nan"), 100), (0, 100)):
            with self.subTest(limits=(lo, hi)):
                with self.assertRaises(ValueError):
                    self.servo.set_limits(lo, hi)

    def test_off_forgets_the_last_command_and_reports_no_measurement(self):
        self.servo.move_to(135)
        self.servo.report()
        self.assertIn("actual position is not measured", self.messages[-1])
        self.servo.release()
        self.assertEqual(self.pwm.duties[-1], 0)
        self.servo.move_to(140)
        self.assertEqual(self.sleeps, [])
        self.assertIn("Position unknown", self.messages[-1])

    def test_prompt_quit_and_ctrl_c_release_and_deinit(self):
        self.prompt(["a 135", "r", "off", "lim 120 150", "u 1500", "q"])
        self.assertEqual(self.pwm.duties[-1], 0)
        self.assertTrue(self.pwm.closed)
        self.setUp()
        self.prompt(["a 135", KeyboardInterrupt()])
        self.assertEqual(self.pwm.duties[-1], 0)
        self.assertTrue(self.pwm.closed)

    def test_invalid_prompt_command_cannot_move_the_servo(self):
        self.prompt(["a nan", "u inf", "lim 100 90", "g 270", "a 135 140", "q"])
        self.assertEqual(self.pwm.duties, [0, 0])
        self.assertTrue(self.pwm.closed)

    def test_interrupt_during_ramp_and_io_error_release_pwm(self):
        def interrupt(_):
            raise KeyboardInterrupt()
        self.servo.sleep_ms = interrupt
        self.prompt(["a 135", "a 145"])
        self.assertEqual(self.pwm.duties[-1], 0)
        self.assertTrue(self.pwm.closed)
        self.setUp()
        with self.assertRaisesRegex(OSError, "input failed"):
            self.prompt([OSError("input failed")])
        self.assertEqual(self.pwm.duties[-1], 0)
        self.assertTrue(self.pwm.closed)


if __name__ == "__main__":
    unittest.main()
