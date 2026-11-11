"""Exercise the standalone line test with synthetic feedback and actual controllers."""

from itertools import chain
from pathlib import Path
import runpy
import unittest

from config import MissionPlan
from drivers.simulated import SimulatedIndicators
from interfaces import DONE, ERROR, NORTH, RUNNING, SOUTH
from line_test_1116.board_main import run_line_test
from line_test_1116.route import FINISH, HOME_MARKER, LOADING, RACK, ROUTES, START, count_side_branches
from line_test_1116.track_motion import ALL_HIGH
from motion import FourSensorCalibration, LineCalibration
from navigation import EventNavigation, validate_route_steps
from routes import build_mission_routes
from tools.simulate import ManualClock
from tools.simulate_line_test_1116 import (
    BACKGROUND, CENTER, FLOOR, FRONT_ONLY, LEFT, LEFT_ELBOW, LEFT_THROUGH, REAR_ONLY, RIGHT,
    SEARCH_SETTINGS, THRESHOLDS, WHITE, LinePlayback, _course_frames, _turn_frames, frame, make_motion,
    run_demo,
)
from tools.simulate_motion import DemoButtons, RecordingDrive


class LineTest1116Tests(unittest.TestCase):
    def test_four_channels_calibrate_independently_including_inverted_readings(self):
        calibration = FourSensorCalibration(BACKGROUND, WHITE, THRESHOLDS)
        self.assertEqual(calibration.read(BACKGROUND), (FLOOR, None))
        self.assertEqual(calibration.read(frame(CENTER)["line"]), (CENTER, 0))
        partly_left = BACKGROUND[2] + 0.25 * (WHITE[2] - BACKGROUND[2])
        pattern, error = calibration.read((WHITE[0], WHITE[1], partly_left, BACKGROUND[3]))
        self.assertEqual(pattern, CENTER)
        self.assertAlmostEqual(error, -0.25)
        self.assertEqual(calibration.read(frame(RIGHT)["line"]), (RIGHT, 1))
        with self.assertRaisesRegex(ValueError, "four finite"):
            calibration.read((1, 2, 3, 4, 5))
        with self.assertRaisesRegex(ValueError, "distinct"):
            FourSensorCalibration(BACKGROUND, BACKGROUND, THRESHOLDS)

    def test_side_channels_steer_in_opposite_directions(self):
        drive = RecordingDrive()
        inputs = LinePlayback((frame(LEFT), frame(RIGHT), frame(CENTER)), drive, None)
        motion = make_motion(inputs, drive)
        for left_is_faster in (False, True):
            motion.observe()
            motion.follow_line()
            left, right = drive.current
            self.assertGreater(left if left_is_faster else right,
                               right if left_is_faster else left)
        motion.observe()
        motion.follow_line()
        left, right = drive.current
        self.assertEqual(left, right)

    def test_uturn_requires_both_longitudinal_sensors_and_verified_heading(self):
        drive = RecordingDrive()
        samples = (
            frame(FLOOR),
            frame(),
            frame(FRONT_ONLY, turn_exit="UTURN"),
            frame(REAR_ONLY, turn_exit="UTURN"),
            frame(turn_exit="UTURN"),
            frame(turn_exit="UTURN"),
            frame(turn_exit="UTURN"),
        )
        motion = make_motion(LinePlayback(samples, drive, None), drive)
        motion.begin_turn("UTURN")
        for _ in range(4):
            motion.observe()
            self.assertEqual(motion.update_turn(), RUNNING)
            self.assertLess(drive.current[0] * drive.current[1], 0)
        for status in (RUNNING, RUNNING, DONE):
            motion.observe()
            self.assertEqual(motion.update_turn(), status)
            self.assertEqual(drive.current, (0, 0))

    def test_missing_rear_confirmation_faults_the_route_at_the_first_uturn(self):
        mission, drive, _ = run_demo("uturn_unconfirmed", verbose=False)
        self.assertEqual(mission.state, mission.FAULT)
        self.assertIn("turn timeout", mission.error)
        self.assertEqual([pose for pose, *_ in mission.navigation.arrivals], [RACK])
        self.assertEqual(mission.navigation.motion.turns[-1], "UTURN")
        self.assertEqual(drive.current, (0, 0))

    def test_board_entry_requires_the_four_sensor_calibration(self):
        drive = RecordingDrive()
        motion = make_motion(LinePlayback((), drive, None), drive)
        motion.calibration = LineCalibration((-1, 1), (0, 0), (1, 1), 0.5)
        with self.assertRaisesRegex(ValueError, "FourSensorCalibration"):
            run_line_test(motion, DemoButtons(drive, False), SimulatedIndicators(),
                          lambda: True, ManualClock())
        self.assertTrue(all(command == (0, 0) for command in drive.commands))

    def test_unfilled_hardware_template_requires_configuration(self):
        template = Path(__file__).resolve().parents[1] / "line_test_1116" / "line_test_hardware.example.py"
        settings = runpy.run_path(str(template))
        self.assertIs(settings["ENABLE_LINE_TEST"], False)
        self.assertEqual(settings["SENSOR_CHANNELS"], (None,) * 4)
        self.assertIsNone(settings["SEARCH_SETTINGS"])
        with self.assertRaisesRegex(ValueError, "configure all four"):
            settings["build_ports"](ManualClock())

    def test_bench_drive_mapping_initializes_at_zero_and_reverses_after_zero_command(self):
        template = Path(__file__).resolve().parents[1] / "line_test_1116" / "line_test_hardware.example.py"
        build_drive = runpy.run_path(str(template))["build_drive"]
        events = []

        class Pin:
            OUT = "out"

            def __init__(self, gpio, mode=None, *, value=None):
                self.gpio = gpio
                events.append(("pin", gpio, mode, value))

            def value(self, level):
                events.append(("direction", self.gpio, level))

        class PWM:
            def __init__(self, pin, *, freq, duty_u16):
                self.gpio = pin.gpio
                events.append(("pwm", self.gpio, freq, duty_u16))

            def duty_u16(self, duty):
                events.append(("duty", self.gpio, duty))

        drive = build_drive(Pin, PWM)
        self.assertEqual(events, [
            ("pin", 7, "out", 0), ("pin", 6, None, None), ("pwm", 6, 1000, 0), ("duty", 6, 0),
            ("pin", 4, "out", 0), ("pin", 5, None, None), ("pwm", 5, 1000, 0), ("duty", 5, 0),
        ])
        events.clear()
        drive.write(0.5, 0.5)
        drive.write(-0.5, -0.5)
        drive.stop()
        self.assertEqual(events, [
            ("duty", 6, 0), ("direction", 7, 1), ("duty", 6, 32767),
            ("duty", 5, 0), ("direction", 4, 0), ("duty", 5, 32767),
            ("duty", 6, 0), ("direction", 7, 0), ("duty", 6, 32767),
            ("duty", 5, 0), ("direction", 4, 1), ("duty", 5, 32767),
            ("duty", 6, 0), ("duty", 5, 0),
        ])

    def test_start_box_junction_can_be_ahead_under_or_behind_the_sensors(self):
        crossing = list(_turn_frames("STRAIGHT", LEFT_THROUGH))
        for placement, prefix in (("ahead", crossing), ("under", crossing[3:]),
                                  ("behind", [])):
            with self.subTest(placement=placement):
                initial = frame(station=HOME_MARKER, aligned=True, parked=True,
                                stationary=True)
                drive = RecordingDrive()
                inputs = LinePlayback(chain((initial,), prefix, _course_frames("normal")),
                                      drive, None)
                mission = run_line_test(make_motion(inputs, drive), DemoButtons(drive, False),
                                        SimulatedIndicators(), lambda: True, ManualClock(),
                                        poll_ms=20)
                self.assertEqual(mission.state, mission.DONE, mission.error)
                self.assertEqual(mission.navigation.location, FINISH)
                turns = mission.navigation.motion.turns
                self.assertEqual(turns[0], "STRAIGHT" if prefix else "LEFT")
                self.assertEqual(drive.current, (0, 0))

    def test_second_start_like_junction_is_rejected_before_the_southeast_corner(self):
        crossing = list(_turn_frames("STRAIGHT", LEFT_THROUGH))
        initial = frame(station=HOME_MARKER, aligned=True, parked=True, stationary=True)
        drive = RecordingDrive()
        inputs = LinePlayback(chain((initial,), crossing, crossing, _course_frames("normal")),
                              drive, None)
        mission = run_line_test(make_motion(inputs, drive), DemoButtons(drive, False),
                                SimulatedIndicators(), lambda: True, ManualClock(), poll_ms=20)
        self.assertEqual(mission.state, mission.FAULT)
        self.assertIn("junction branches do not match", mission.error)
        self.assertEqual(mission.navigation.motion.turns, ["STRAIGHT"])
        self.assertIsNone(mission.navigation.location)
        self.assertEqual(drive.current, (0, 0))

    def test_optional_junction_only_accepts_an_unambiguous_straight_departure(self):
        optional = ("OPTIONAL_JUNCTION", ("STRAIGHT", ("LEFT", "STRAIGHT")))
        corner = ("CHECKED_JUNCTION", ("LEFT", ("LEFT",)))
        end = ("MARKER", "rack")
        valid = (optional, corner, end)
        self.assertEqual(validate_route_steps(valid), valid)
        invalid = (
            (corner, optional, corner, end),
            (("OPTIONAL_JUNCTION", ("LEFT", ("LEFT", "STRAIGHT"))), corner, end),
            (optional, ("CHECKED_JUNCTION", ("LEFT", ("LEFT", "STRAIGHT"))), end),
            (optional, end),
        )
        for steps in invalid:
            with self.subTest(steps=steps), self.assertRaises(ValueError):
                validate_route_steps(steps)

    def test_compiled_route_rejects_an_optional_junction_after_an_intermediate_leg(self):
        plan = MissionPlan(("pickup",), {("pickup", NORTH): "pickup",
                                        ("pickup", SOUTH): "pickup"}, "home")
        legs = {
            ("home", "checkpoint"): (("MARKER", "checkpoint"),),
            ("checkpoint", "pickup"): (
                ("OPTIONAL_JUNCTION", ("STRAIGHT", ("LEFT", "STRAIGHT"))),
                ("CHECKED_JUNCTION", ("LEFT", ("LEFT",))),
                ("MARKER", "pickup"),
            ),
            ("pickup", "home"): (("MARKER", "home"),),
        }
        with self.assertRaisesRegex(ValueError, "step zero"):
            build_mission_routes(plan, legs)

    def test_optional_departure_cannot_advance_from_elapsed_time(self):
        initial = frame(station=HOME_MARKER, aligned=True, parked=True, stationary=True)
        drive = RecordingDrive()
        inputs = LinePlayback((initial,), drive, frame())
        mission = run_line_test(make_motion(inputs, drive), DemoButtons(drive, False),
                                SimulatedIndicators(), lambda: True, ManualClock(), poll_ms=20,
                                navigation_settings={"step_timeout_ms": 100})
        self.assertEqual(mission.state, mission.FAULT)
        self.assertIn("step timeout", mission.error)
        self.assertEqual(mission.navigation.motion.turns, [])
        self.assertIsNone(mission.navigation.location)
        self.assertEqual(drive.current, (0, 0))

    def test_stop_during_the_optional_start_junction_keeps_wheels_stopped(self):
        initial = frame(station=HOME_MARKER, aligned=True, parked=True, stationary=True)
        crossing = list(_turn_frames("STRAIGHT", LEFT_THROUGH))[3:]
        drive = RecordingDrive()
        inputs = LinePlayback(chain((initial,), crossing, _course_frames("normal")), drive, None)

        class Buttons:
            started = False

            def read(self):
                start = not self.started
                self.started = True
                return start, drive.current != (0, 0)

        mission = run_line_test(make_motion(inputs, drive), Buttons(), SimulatedIndicators(),
                                lambda: True, ManualClock(), poll_ms=20)
        self.assertEqual(mission.state, mission.STOPPED)
        self.assertEqual(mission.navigation.motion.turns, ["STRAIGHT"])
        self.assertEqual(drive.current, (0, 0))
        commands = len(drive.commands)
        self.assertEqual(mission.tick(start=True), mission.STOPPED)
        self.assertEqual(len(drive.commands), commands)

    def test_board_entry_checks_initial_pose_and_runs_fixed_route(self):
        cases = ((True, True, True, "DONE"), (False, True, True, "FAULT"),
                 (True, False, True, "FAULT"), (True, True, False, "FAULT"))
        for facing_east, parked, stationary, expected in cases:
            with self.subTest(east=facing_east, parked=parked, stationary=stationary):
                initial = frame(ALL_HIGH, station=HOME_MARKER, aligned=True, parked=parked,
                                stationary=stationary)
                drive = RecordingDrive()
                clock = ManualClock()
                inputs = LinePlayback(chain((initial, frame(ALL_HIGH)), _course_frames("normal")),
                                      drive, None)
                mission = run_line_test(make_motion(inputs, drive, clock), DemoButtons(drive, False),
                                        SimulatedIndicators(), lambda: facing_east, clock,
                                        poll_ms=20)
                self.assertEqual(mission.state, expected)
                self.assertEqual(drive.current, (0, 0))
                if expected == "DONE":
                    self.assertEqual(mission.navigation.location, FINISH)
                    first = next(pair for pair in drive.commands if pair != (0, 0))
                    self.assertEqual(first, (0.24, 0.24))
                else:
                    self.assertIn("start pose is unconfirmed", mission.error)
                    self.assertTrue(all(command == (0, 0) for command in drive.commands))

    def test_complete_route_requires_stationary_pickup_unload_and_full_parking(self):
        mission, drive, _ = run_demo(verbose=False)
        nav = mission.navigation
        self.assertEqual((mission.state, nav.location), (mission.DONE, FINISH))
        self.assertEqual([pose for pose, _, _ in nav.departures], [RACK, LOADING, FINISH])
        self.assertEqual([(pose, stationary, parked) for pose, _, _, stationary, parked in nav.arrivals],
                         [(RACK, True, False), (LOADING, True, False), (FINISH, True, True)])
        self.assertEqual(nav.motion.turns, [
            "LEFT", "STRAIGHT", "STRAIGHT", "STRAIGHT", "STRAIGHT", "LEFT",
            "UTURN", "RIGHT", "STRAIGHT", "STRAIGHT", "RIGHT",
            "UTURN", "RIGHT", "STRAIGHT", "RIGHT",
        ])
        for arrival, departure in zip(nav.arrivals, nav.departures[1:]):
            self.assertEqual(departure[1] - arrival[1], 800)
            self.assertTrue(all(command == (0, 0) for command in drive.commands[arrival[2]:departure[2]]))
        self.assertEqual(drive.current, (0, 0))

    def test_wrong_junction_signature_or_persistent_line_loss_stops_before_turn(self):
        for scenario, reason in (("wrong_junction", "junction branches do not match"),
                                 ("lost_line", "line lost")):
            with self.subTest(scenario=scenario):
                mission, drive, _ = run_demo(scenario, verbose=False)
                self.assertEqual(mission.state, mission.FAULT)
                self.assertIn(reason, mission.error)
                self.assertEqual(mission.navigation.motion.turns, [])
                self.assertIsNone(mission.navigation.location)
                self.assertTrue(any(command != (0, 0) for command in drive.commands))
                self.assertEqual(drive.current, (0, 0))

    def test_partial_box_approach_cannot_count_as_parked(self):
        mission, drive, _ = run_demo("parking_unconfirmed", verbose=False)
        nav = mission.navigation
        self.assertEqual(mission.state, mission.FAULT)
        self.assertIn("step timeout", mission.error)
        self.assertEqual([pose for pose, *_ in nav.arrivals], [RACK, LOADING])
        self.assertTrue(nav.motion.inputs.last["aligned"])
        self.assertFalse(nav.motion.inputs.last["parked"])
        self.assertEqual(drive.current, (0, 0))

    def test_stop_during_turn_cancels_drive_and_latches(self):
        mission, drive, _ = run_demo("stop", verbose=False)
        self.assertEqual(mission.state, mission.STOPPED)
        self.assertTrue(any(left * right < 0 for left, right in drive.commands))
        self.assertEqual(drive.current, (0, 0))
        command_count = len(drive.commands)
        self.assertEqual(mission.tick(start=True), mission.STOPPED)
        self.assertEqual(len(drive.commands), command_count)

    def test_unconfirmed_start_pose_cannot_command_drive(self):
        mission, drive, _ = run_demo("start_unready", verbose=False)
        self.assertEqual(mission.state, mission.FAULT)
        self.assertIn("start pose is unconfirmed", mission.error)
        self.assertEqual(mission.navigation.location, START)
        self.assertEqual(mission.navigation.departures, [])
        self.assertTrue(all(command == (0, 0) for command in drive.commands))

    def test_counted_branch_sequence_works_for_either_side(self):
        for side in ("LEFT", "RIGHT"):
            with self.subTest(side=side):
                steps = count_side_branches(side, 3)
                self.assertEqual([direction for _, (direction, _) in steps], ["STRAIGHT", "STRAIGHT", side])
                self.assertTrue(all(branches == (side, "STRAIGHT") for _, (_, branches) in steps))
                crossing, = count_side_branches(side, 1, turn_at_last=False)
                self.assertEqual(crossing, ("CHECKED_JUNCTION", ("STRAIGHT", (side, "STRAIGHT"))))

    def test_noisy_side_readings_do_not_consume_a_branch_or_shift_the_target(self):
        mission, drive, _ = run_demo("noisy_branch", verbose=False)
        self.assertEqual(mission.state, mission.DONE, mission.error)
        self.assertEqual([pose for pose, *_ in mission.navigation.arrivals], [RACK, LOADING, FINISH])
        self.assertEqual(mission.navigation.motion.turns[:6],
                         ["LEFT", "STRAIGHT", "STRAIGHT", "STRAIGHT", "STRAIGHT", "LEFT"])
        self.assertEqual(drive.current, (0, 0))

    def test_corner_without_a_side_reading_probes_before_turning(self):
        mission, drive, _ = run_demo("corner_probe", verbose=False)
        self.assertEqual(mission.state, mission.DONE, mission.error)
        search_power = SEARCH_SETTINGS["power"]
        probe = drive.commands.index((search_power, search_power))
        first_pivot = next(i for i, (left, right) in enumerate(drive.commands) if left * right < 0)
        self.assertLess(probe, first_pivot)
        self.assertEqual(drive.current, (0, 0))

    def test_oscillating_corner_candidates_cannot_extend_probe_deadline(self):
        clock = ManualClock()
        drive = RecordingDrive()
        noise = (frame(LEFT_ELBOW), frame(LEFT_THROUGH))
        inputs = LinePlayback(chain((frame(REAR_ONLY),), noise * 20), drive, None)
        motion = make_motion(inputs, drive, clock)
        navigation = EventNavigation(ROUTES, motion, clock, START, parking_target=FINISH)
        navigation.start(RACK)
        for _ in range(SEARCH_SETTINGS["timeout_ms"] // 20):
            self.assertEqual(navigation.update(), RUNNING)
            clock.advance(20)
        self.assertEqual(navigation.update(), ERROR)
        self.assertIn("junction search", navigation.error)
        self.assertEqual(motion.turns, [])
        self.assertEqual(drive.current, (0, 0))

    def test_overshoot_recovers_the_same_left_and_right_targets(self):
        mission, drive, _ = run_demo("overshoot", verbose=False)
        self.assertEqual(mission.state, mission.DONE, mission.error)
        nav = mission.navigation
        self.assertEqual([pose for pose, *_ in nav.arrivals], [RACK, LOADING, FINISH])
        for start, end in ((0, nav.arrivals[0][2]), (nav.arrivals[0][2], nav.arrivals[1][2])):
            commands = drive.commands[start:end]
            index = next(i for i, (left, right) in enumerate(commands) if left < 0 and right < 0)
            self.assertEqual(commands[index - 1], (0, 0))
            self.assertIn((0, 0), commands[index + 1:])
        self.assertEqual(nav.motion.turns.count("UTURN"), 2)
        self.assertEqual(drive.current, (0, 0))

    def test_alignment_search_is_bounded_and_stops_before_reversing(self):
        mission, drive, _ = run_demo("alignment_failed", verbose=False)
        self.assertEqual(mission.state, mission.FAULT)
        self.assertIn("junction alignment", mission.error)
        self.assertEqual(mission.navigation.motion.turns,
                         ["LEFT", "STRAIGHT", "STRAIGHT", "STRAIGHT", "STRAIGHT"])
        start = next(i for i, (left, right) in enumerate(drive.commands) if left < 0 and right < 0)
        direction = 0
        pulses = []
        for left, right in drive.commands[start:]:
            self.assertEqual(left, right)
            if not left:
                direction = 0
            elif not direction:
                direction = 1 if left > 0 else -1
                pulses.append(direction)
            else:
                self.assertGreater(left * direction, 0)
        self.assertEqual(pulses, [-1, 1, -1])
        self.assertEqual(len(pulses), SEARCH_SETTINGS["max_pulses"])
        self.assertEqual(drive.current, (0, 0))

    def test_lost_longitudinal_reference_cancels_active_search(self):
        clock = ManualClock()
        drive = RecordingDrive()
        motion = make_motion(LinePlayback((frame(), frame(FLOOR)), drive, None), drive, clock)
        motion.begin_junction_turn("RIGHT", ("RIGHT", "STRAIGHT"))
        motion.observe()
        self.assertEqual(motion.update_turn(), RUNNING)
        self.assertTrue(all(command < 0 for command in drive.current))
        clock.advance(20)
        motion.observe()
        self.assertEqual(motion.update_turn(), ERROR)
        self.assertEqual(motion.turns, [])
        self.assertEqual(drive.current, (0, 0))

    def test_stop_during_search_latches_and_zeroes_the_drive(self):
        mission, drive, _ = run_demo("stop_during_search", verbose=False)
        self.assertEqual(mission.state, mission.STOPPED)
        self.assertTrue(any(left < 0 and right < 0 for left, right in drive.commands))
        self.assertEqual(drive.current, (0, 0))
        count = len(drive.commands)
        self.assertEqual(mission.tick(start=True), mission.STOPPED)
        self.assertEqual(len(drive.commands), count)


if __name__ == "__main__":
    unittest.main()
