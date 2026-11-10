"""Exercise calibrated steering and turn feedback over synthetic ports."""

import unittest

from interfaces import DONE, ERROR, RUNNING
from motion import LineCalibration, LineMotion, SpeedProfile


BACKGROUND = (1000, 3000, 1000)
LINE = (3000, 1000, 3000)
CENTER = (0, 1, 0)
LEFT_EDGE = (1, 0, 0)
RIGHT_EDGE = (0, 0, 1)
JUNCTION = (1, 1, 1)
UNKNOWN = (1, 0, 1)
CLEAR = (0, 0, 0)


def reading(pattern=CENTER, **feedback):
    raw = tuple(LINE[i] if active else BACKGROUND[i] for i, active in enumerate(pattern))
    frame = {"line": raw, "stationary": False, "blocked": False,
             "loaded": False, "ramp": False}
    frame.update(feedback)
    return frame


class FakeInputs:
    def __init__(self):
        self.frame = reading()
        self.samples = 0

    def sample(self):
        self.samples += 1
        return self.frame


class RecordingDrive:
    def __init__(self):
        self.commands = []

    def write(self, left, right):
        self.commands.append((left, right))

    def stop(self):
        self.write(0, 0)


def calibration():
    return LineCalibration((-1, 0, 1), BACKGROUND, LINE, 0.5)


def make_motion(confirmations=2, uturn_direction="RIGHT"):
    inputs = FakeInputs()
    drive = RecordingDrive()
    profiles = {
        (False, False): SpeedProfile(0.5, 0.4, 0.8),
        (True, False): SpeedProfile(0.35, 0.3, 0.55),
        (False, True): SpeedProfile(0.3, 0.25, 0.45),
        (True, True): SpeedProfile(0.2, 0.15, 0.3),
    }
    motion = LineMotion(inputs, drive, calibration(), (LEFT_EDGE, CENTER, RIGHT_EDGE),
                        {JUNCTION: ("LEFT", "STRAIGHT", "RIGHT")}, profiles,
                        steer_gain=0.8, center_tolerance=0.15, approach_power=0.15,
                        turn_confirmations=confirmations, home_marker="home",
                        uturn_direction=uturn_direction)
    return motion, inputs, drive


class LineCalibrationTests(unittest.TestCase):
    def test_mixed_polarity_and_analog_weighting(self):
        sensor = calibration()
        self.assertEqual(sensor.read(BACKGROUND), (CLEAR, None))
        self.assertEqual(sensor.read((1000, 1000, 1000)), (CENTER, 0))
        pattern, position = sensor.read((2000, 3000, 3000))
        self.assertEqual(pattern, UNKNOWN)
        self.assertAlmostEqual(position, 1 / 3)
        pattern, position = sensor.read((6000, 3000, 2000))
        self.assertEqual(pattern, UNKNOWN)
        self.assertAlmostEqual(position, -1 / 3)

    def test_invalid_readings_are_rejected(self):
        sensor = calibration()
        for raw in (None, (0, 1), (0, True, 0), (0, float("nan"), 0),
                    (0, float("inf"), 0), ("1000", 3000, 1000)):
            with self.subTest(raw=raw), self.assertRaises(ValueError):
                sensor.read(raw)

    def test_invalid_calibration_is_rejected(self):
        cases = (
            ((-1, 0, 1), BACKGROUND, (1000, 1000, 3000), 0.5),
            ((0, -1, 1), BACKGROUND, LINE, 0.5),
            ((-1, 0, 1), BACKGROUND, LINE, 0),
            ((-1, 0, 1), BACKGROUND, LINE, 1.01),
            ((-1, 0, 1), BACKGROUND, (3000, 1000), 0.5),
        )
        for args in cases:
            with self.subTest(args=args), self.assertRaises(ValueError):
                LineCalibration(*args)


class LineMotionTests(unittest.TestCase):
    def setUp(self):
        self.motion, self.inputs, self.drive = make_motion()

    def observe(self, pattern=CENTER, **feedback):
        self.inputs.frame = reading(pattern, **feedback)
        return self.motion.observe()

    def follow(self, pattern=CENTER, **feedback):
        self.observe(pattern, **feedback)
        self.motion.follow_line()
        return self.drive.commands[-1]

    def turn(self, pattern=CENTER, **feedback):
        self.observe(pattern, **feedback)
        return self.motion.update_turn()

    def test_construction_has_no_sensor_or_motor_io(self):
        self.assertEqual(self.inputs.samples, 0)
        self.assertEqual(self.drive.commands, [])

    def test_wheel_correction_turns_towards_line_and_stays_within_limit(self):
        self.assertEqual(self.follow(), (0.5, 0.5))
        self.assertEqual(self.follow(LEFT_EDGE), (0, 0.8))
        self.assertEqual(self.follow(RIGHT_EDGE), (0.8, 0))

    def test_loaded_ramp_and_station_context_select_configured_speed_caps(self):
        self.assertEqual(self.follow(loaded=True), (0.35, 0.35))
        self.assertEqual(self.follow(ramp=True), (0.3, 0.3))
        self.assertEqual(self.follow(loaded=True, ramp=True), (0.2, 0.2))
        self.assertEqual(self.follow(RIGHT_EDGE, loaded=True, ramp=True), (0.3, 0))
        self.assertEqual(self.follow(RIGHT_EDGE, station="pickup"), (0.15, 0))

    def test_junction_observation_identifies_available_branches_and_slows(self):
        frame = self.observe(JUNCTION)
        self.assertEqual(frame["branches"], ("LEFT", "STRAIGHT", "RIGHT"))
        self.motion.follow_line()
        self.assertEqual(self.drive.commands[-1], (0.15, 0.15))

    def test_following_stops_on_unknown_pattern_lost_line_or_obstruction(self):
        for pattern, feedback in ((UNKNOWN, {}), (CLEAR, {}), (CENTER, {"blocked": True})):
            with self.subTest(pattern=pattern, feedback=feedback):
                self.assertEqual(self.follow(), (0.5, 0.5))
                self.assertEqual(self.follow(pattern, **feedback), (0, 0))

    def test_each_motion_update_requires_a_fresh_frame(self):
        self.assertEqual(self.follow(), (0.5, 0.5))
        with self.assertRaises(RuntimeError):
            self.motion.follow_line()
        self.assertEqual(self.drive.commands[-1], (0, 0))
        self.motion.begin_turn("LEFT")
        self.assertEqual(self.turn(), RUNNING)
        self.assertEqual(self.drive.commands[-1], (-0.4, 0.4))
        with self.assertRaises(RuntimeError):
            self.motion.update_turn()
        self.assertEqual(self.drive.commands[-1], (0, 0))

    def test_invalid_observation_does_not_leave_last_valid_frame_usable(self):
        for key in ("stationary", "blocked", "loaded", "ramp"):
            with self.subTest(key=key):
                self.observe()
                self.inputs.frame = reading()
                del self.inputs.frame[key]
                with self.assertRaises(ValueError):
                    self.motion.observe()
                with self.assertRaises(RuntimeError):
                    self.motion.follow_line()
                self.assertEqual(self.drive.commands[-1], (0, 0))

    def test_pickup_needs_alignment_and_home_needs_alignment_and_full_parking(self):
        self.assertIsNone(self.observe(station="pickup")["marker"])
        self.assertEqual(self.observe(station="pickup", aligned=True)["marker"], "pickup")
        self.assertIsNone(self.observe(station="home", aligned=True)["marker"])
        self.assertIsNone(self.observe(station="home", parked=True)["marker"])
        self.assertEqual(self.observe(station="home", aligned=True, parked=True)["marker"],
                         "home")

    def test_pivot_signs_and_configured_uturn_direction_use_current_profile(self):
        for direction, expected in (("LEFT", (-0.15, 0.15)), ("RIGHT", (0.15, -0.15)),
                                    ("UTURN", (0.15, -0.15))):
            with self.subTest(direction=direction):
                self.motion.begin_turn(direction)
                self.assertEqual(self.turn(loaded=True, ramp=True), RUNNING)
                self.assertEqual(self.drive.commands[-1], expected)
                self.motion.stop()
        motion, _, drive = make_motion(uturn_direction="LEFT")
        motion.begin_turn("UTURN")
        motion.observe()
        self.assertEqual(motion.update_turn(), RUNNING)
        self.assertEqual(drive.commands[-1], (-0.4, 0.4))

    def test_pivot_requires_departure_and_a_fresh_centered_matching_exit(self):
        self.motion.begin_turn("LEFT")
        for pattern, witness in ((CENTER, "LEFT"), (CLEAR, "LEFT"), (CENTER, "LEFT"),
                                 (CLEAR, None), (LEFT_EDGE, "LEFT")):
            with self.subTest(pattern=pattern, witness=witness):
                self.assertEqual(self.turn(pattern, turn_exit=witness, stationary=True), RUNNING)
                self.assertEqual(self.drive.commands[-1], (-0.4, 0.4))
        self.assertEqual(self.turn(turn_exit="LEFT"), RUNNING)
        self.assertEqual(self.drive.commands[-1], (0, 0))
        self.assertEqual(self.turn(turn_exit="LEFT", stationary=True), RUNNING)
        self.assertEqual(self.turn(turn_exit="LEFT", stationary=True), DONE)
        self.assertEqual(self.drive.commands[-1], (0, 0))

    def test_first_matching_sample_cannot_confirm_stopped_before_zero_command(self):
        self.motion, self.inputs, self.drive = make_motion(confirmations=1)
        self.motion.begin_turn("RIGHT")
        self.assertEqual(self.turn(CLEAR), RUNNING)
        self.assertEqual(self.drive.commands[-1], (0.4, -0.4))
        self.assertEqual(self.turn(turn_exit="RIGHT", stationary=True), RUNNING)
        self.assertEqual(self.drive.commands[-1], (0, 0))
        self.assertEqual(self.turn(turn_exit="RIGHT", stationary=True), DONE)

    def test_motion_during_stopping_resets_stationary_confirmation(self):
        self.motion.begin_turn("LEFT")
        self.assertEqual(self.turn(CLEAR), RUNNING)
        for stationary in (False, True, False, True):
            self.assertEqual(self.turn(turn_exit="LEFT", stationary=stationary), RUNNING)
            self.assertEqual(self.drive.commands[-1], (0, 0))
        self.assertEqual(self.turn(turn_exit="LEFT", stationary=True), DONE)

    def test_straight_holds_on_uncertain_line_and_confirms_only_centered_and_stopped(self):
        self.motion.begin_turn("STRAIGHT")
        for pattern in (UNKNOWN, CLEAR):
            self.assertEqual(self.turn(pattern, stationary=True), RUNNING)
            self.assertEqual(self.drive.commands[-1], (0, 0))
        self.assertEqual(self.turn(JUNCTION), RUNNING)
        self.assertEqual(self.drive.commands[-1], (0.15, 0.15))
        for _ in range(3):
            # A junction pattern can flicker while the chassis is still stopped.
            self.assertEqual(self.turn(stationary=True), RUNNING)
            self.assertEqual(self.drive.commands[-1], (0.15, 0.15))
        self.assertEqual(self.turn(stationary=False), RUNNING)
        self.assertEqual(self.drive.commands[-1], (0, 0))
        self.assertEqual(self.turn(stationary=True), RUNNING)
        self.assertEqual(self.turn(stationary=True), DONE)

    def test_turn_fault_stops_on_obstruction_or_new_wrong_exit(self):
        self.motion.begin_turn("LEFT")
        self.assertEqual(self.turn(CLEAR), RUNNING)
        self.assertEqual(self.turn(turn_exit="RIGHT"), ERROR)
        self.assertEqual(self.drive.commands[-1], (0, 0))
        self.assertEqual(self.motion.update_turn(), ERROR)
        self.motion.begin_turn("RIGHT")
        self.assertEqual(self.turn(CLEAR), RUNNING)
        self.assertEqual(self.turn(blocked=True), ERROR)
        self.assertEqual(self.drive.commands[-1], (0, 0))


if __name__ == "__main__":
    unittest.main()
