"""Check the motion IO boundary with fake ADCs, feedback and motors."""

import unittest

from drivers.motion_ports import AnalogMotionInputs, DifferentialDrive, DigitalMotionInputs
from motion import FourSensorCalibration


class FakeADC:
    def __init__(self, value):
        self.value = value
        self.reads = 0

    def read_u16(self):
        self.reads += 1
        if isinstance(self.value, BaseException):
            raise self.value
        return self.value


class FakeFeedback:
    def __init__(self, frame):
        self.frame = frame
        self.reads = 0

    def sample(self):
        self.reads += 1
        if isinstance(self.frame, BaseException):
            raise self.frame
        return self.frame


class FakeMotor:
    def __init__(self):
        self.commands = []
        self.output = 0
        self.failures = {}

    def write(self, command):
        self.commands.append(command)
        self.output = command
        if command in self.failures:
            raise self.failures[command]


class AnalogMotionInputsTests(unittest.TestCase):
    def test_constructor_leaves_supplied_providers_untouched(self):
        adc, feedback = FakeADC(100), FakeFeedback({})
        AnalogMotionInputs((adc,), feedback)
        self.assertEqual((adc.reads, feedback.reads), (0, 0))

    def test_each_sample_combines_ordered_adc_counts_with_current_feedback(self):
        left, right = FakeADC(0), FakeADC(65535)
        feedback = FakeFeedback({"stationary": False, "station": "pickup"})
        port = AnalogMotionInputs((left, right), feedback)

        first = port.sample()
        self.assertEqual(first, {"stationary": False, "station": "pickup",
                                 "line": (0, 65535)})
        self.assertNotIn("line", feedback.frame)
        feedback.frame.update(stationary=True, aligned=True)
        left.value = 200
        self.assertEqual(port.sample(), {"stationary": True, "station": "pickup",
                                         "aligned": True, "line": (200, 65535)})
        self.assertIs(first["stationary"], False)
        self.assertEqual((left.reads, right.reads, feedback.reads), (2, 2, 2))

    def test_requires_a_line_channel(self):
        with self.assertRaises(ValueError):
            AnalogMotionInputs((), FakeFeedback({}))

    def test_rejects_invalid_adc_counts(self):
        for value in (True, 3.5, -1, 65536, None):
            with self.subTest(value=value), self.assertRaises(ValueError):
                AnalogMotionInputs((FakeADC(value),), FakeFeedback({})).sample()

    def test_rejects_feedback_with_a_conflicting_line_field_or_wrong_shape(self):
        for frame in ({"line": (123,)}, None, (("stationary", True),)):
            with self.subTest(frame=frame), self.assertRaises(ValueError):
                AnalogMotionInputs((FakeADC(0),), FakeFeedback(frame)).sample()

    def test_read_errors_propagate_instead_of_returning_an_incomplete_frame(self):
        adc_error = OSError("line ADC failed")
        port = AnalogMotionInputs((FakeADC(123), FakeADC(adc_error)), FakeFeedback({}))
        with self.assertRaises(OSError) as raised:
            port.sample()
        self.assertIs(raised.exception, adc_error)
        feedback_error = OSError("motion feedback failed")
        port = AnalogMotionInputs((FakeADC(123),), FakeFeedback(feedback_error))
        with self.assertRaises(OSError) as raised:
            port.sample()
        self.assertIs(raised.exception, feedback_error)


class DigitalMotionInputsTests(unittest.TestCase):
    class Pin:
        def __init__(self, level):
            self.level = level

        def value(self):
            return self.level

    def test_digital_levels_preserve_front_rear_left_right_and_fresh_feedback(self):
        pins = tuple(self.Pin(level) for level in (1, 1, 0, 1))
        feedback = FakeFeedback({"stationary": False})
        port = DigitalMotionInputs(pins, feedback)
        calibration = FourSensorCalibration((0,) * 4, (1,) * 4, (0.5,) * 4)
        first = port.sample()
        self.assertEqual(calibration.read(first["line"]), ((1, 1, 0, 1), 1))
        pins[2].level, pins[3].level = 1, 0
        feedback.frame["stationary"] = True
        next_frame = port.sample()
        self.assertEqual(calibration.read(next_frame["line"]), ((1, 1, 1, 0), -1))
        self.assertIs(next_frame["stationary"], True)
        self.assertIs(first["stationary"], False)
        self.assertNotIn("line", feedback.frame)

    def test_invalid_digital_levels_are_rejected_before_reading_feedback(self):
        feedback = FakeFeedback({})
        with self.assertRaisesRegex(ValueError, "four digital"):
            DigitalMotionInputs((self.Pin(1),) * 3, feedback)
        for level in (2, -1, True, None):
            with self.subTest(level=level), self.assertRaisesRegex(ValueError, "0 or 1"):
                DigitalMotionInputs((self.Pin(level),) * 4, feedback).sample()
        self.assertEqual(feedback.reads, 0)


class DifferentialDriveTests(unittest.TestCase):
    def setUp(self):
        self.left, self.right = FakeMotor(), FakeMotor()
        self.drive = DifferentialDrive(self.left, self.right, 1, -1)

    def test_constructor_does_not_send_outputs(self):
        self.assertEqual((self.left.commands, self.right.commands), ([], []))

    def test_applies_each_polarity_and_repeated_stop_commands_zero_to_both(self):
        self.drive.write(1, 0.5)
        self.drive.write(-0.25, -1)
        self.drive.stop()
        self.drive.stop()
        self.assertEqual(self.left.commands, [1, -0.25, 0, 0])
        self.assertEqual(self.right.commands, [-0.5, 1, 0, 0])

    def test_rejects_invalid_motor_sign_before_writes(self):
        for sign in (True, 0, 2, -1.0, None):
            with self.subTest(sign=sign), self.assertRaises(ValueError):
                DifferentialDrive(self.left, self.right, 1, sign)
        self.assertEqual((self.left.commands, self.right.commands), ([], []))

    def test_validates_both_commands_before_writing_either(self):
        for value in (True, 1.01, -1.01, float("nan"), float("inf"), None, "1"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                self.drive.write(0.25, value)
        with self.assertRaises(ValueError):
            self.drive.write(-2, 0.25)
        self.assertEqual((self.left.commands, self.right.commands), ([], []))

    def test_stop_attempts_both_wheels_and_preserves_first_failure(self):
        left_error = OSError("left stop failed")
        self.left.failures[0] = left_error
        self.right.failures[0] = OSError("right stop failed")
        with self.assertRaises(OSError) as raised:
            self.drive.stop()
        self.assertIs(raised.exception, left_error)
        self.assertEqual((self.left.commands, self.right.commands), ([0], [0]))

    def test_failed_second_output_stops_both_and_preserves_original_error(self):
        drive_error = OSError("right write failed after applying the command")
        self.right.failures[-0.5] = drive_error
        self.left.failures[0] = OSError("left stop failed after applying zero")
        with self.assertRaises(OSError) as raised:
            self.drive.write(0.5, 0.5)
        self.assertIs(raised.exception, drive_error)
        self.assertEqual((self.left.output, self.right.output), (0, 0))
        self.assertEqual((self.left.commands, self.right.commands),
                         ([0.5, 0], [-0.5, 0]))

    def test_interrupted_first_output_stops_both_without_issuing_right_drive(self):
        interrupt = KeyboardInterrupt()
        self.left.failures[0.5] = interrupt
        with self.assertRaises(KeyboardInterrupt) as raised:
            self.drive.write(0.5, 0.5)
        self.assertIs(raised.exception, interrupt)
        self.assertEqual((self.left.output, self.right.output), (0, 0))
        self.assertEqual((self.left.commands, self.right.commands), ([0.5, 0], [0]))


if __name__ == "__main__":
    unittest.main()
