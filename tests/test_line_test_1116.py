"""Exercise the standalone line test with synthetic feedback and actual controllers."""

from itertools import chain
import unittest

from config import MissionPlan
from drivers.simulated import SimulatedIndicators
from interfaces import NORTH, SOUTH
from line_test_1116.board_main import run_line_test
from line_test_1116.route import FINISH, HOME_MARKER, LOADING, RACK, START
from navigation import validate_route_steps
from routes import build_mission_routes
from tools.simulate import ManualClock
from tools.simulate_line_test_1116 import (
    LEFT_THROUGH, LinePlayback, _course_frames, _turn_frames, make_motion, run_demo,
)
from tools.simulate_motion import DemoButtons, RecordingDrive, frame


class LineTest1116Tests(unittest.TestCase):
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
                initial = frame(station=HOME_MARKER, aligned=True, parked=parked,
                                stationary=stationary)
                drive = RecordingDrive()
                inputs = LinePlayback(chain((initial,), _course_frames("normal")), drive, None)
                mission = run_line_test(make_motion(inputs, drive), DemoButtons(drive, False),
                                        SimulatedIndicators(), lambda: facing_east, ManualClock(),
                                        poll_ms=20)
                self.assertEqual(mission.state, expected)
                self.assertEqual(drive.current, (0, 0))
                if expected == "DONE":
                    self.assertEqual(mission.navigation.location, FINISH)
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


if __name__ == "__main__":
    unittest.main()
