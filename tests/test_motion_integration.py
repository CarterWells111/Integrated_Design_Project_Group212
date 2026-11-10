"""Integration coverage with synthetic raw readings and wheel commands."""

import unittest

from interfaces import SOUTH
from mission import Mission
from motion import LineCalibration, LineMotion, SpeedProfile
from tools.simulate_motion import RecordingDrive, run_demo


class MotionIntegrationTests(unittest.TestCase):
    def test_modelled_offset_shrinks_under_closed_loop_steering(self):
        class Model:
            offset = 0.6

            def sample(self):
                return {"line": (500 * (1 - self.offset), 500 * (1 + self.offset)),
                        "stationary": False, "blocked": False, "loaded": False, "ramp": False}

        model = Model()
        drive = RecordingDrive()
        profile = SpeedProfile(0.45, 0.3, 0.8)
        profiles = {(loaded, ramp): profile for loaded in (False, True) for ramp in (False, True)}
        motion = LineMotion(model, drive, LineCalibration((-1, 1), (0, 0), (1000, 1000), 0.1),
                            ((1, 1),), {}, profiles, steer_gain=0.5, center_tolerance=0.1,
                            approach_power=0.25, turn_confirmations=2, home_marker="home",
                            uturn_direction="LEFT")
        for _ in range(20):
            motion.observe()
            motion.follow_line()
            left, right = drive.current
            # Minimal steering model: a faster left wheel moves the line left in view.
            model.offset -= 0.3 * (left - right)
        self.assertLess(abs(model.offset), 0.01)
        self.assertTrue(all(0 <= left <= 0.8 and 0 <= right <= 0.8
                            for left, right in drive.commands))

    def test_two_deliveries_and_park_across_five_segment_lengths(self):
        for length in (2, 4, 6, 12, 20):
            with self.subTest(length=length):
                mission, drive, _ = run_demo(straight_samples=length, verbose=False)
                self.assertEqual(mission.state, Mission.DONE)
                self.assertEqual(mission.delivery_count, 2)
                self.assertEqual(mission.navigation.location, mission.plan.home)
                self.assertEqual(drive.current, (0, 0))
                self.assertIn((0.27, -0.27), drive.commands)  # Loaded ramp turn.
                self.assertIn((-0.42, 0.42), drive.commands)  # Unloaded left turn.

    def test_empty_bay_is_reached_and_skipped(self):
        mission, drive, _ = run_demo("empty", verbose=False)
        self.assertEqual((mission.state, mission.delivery_count), (Mission.DONE, 1))
        self.assertEqual(mission.skipped, [(mission.plan.pickups[0], "EMPTY")])
        self.assertEqual(drive.current, (0, 0))

    def test_transient_loss_stops_then_resumes_on_valid_samples(self):
        mission, drive, _ = run_demo("transient_loss", verbose=False)
        self.assertEqual((mission.state, mission.delivery_count), (Mission.DONE, 2))
        self.assertNotEqual(drive.commands[1], (0, 0))
        self.assertEqual(drive.commands[2:4], [(0, 0), (0, 0)])
        self.assertNotEqual(drive.commands[4], (0, 0))

    def test_missing_motion_or_parking_evidence_fails_safely(self):
        cases = (("lost_line", 0, "line lost"), ("stalled_turn", 0, "turn timeout"),
                 ("blocked", 0, "path blocked"), ("parking_unconfirmed", 2, "step timeout"))
        for scenario, deliveries, reason in cases:
            with self.subTest(scenario=scenario):
                mission, drive, _ = run_demo(scenario, verbose=False)
                self.assertEqual(mission.state, Mission.FAULT)
                self.assertEqual(mission.delivery_count, deliveries)
                self.assertIn(reason, mission.navigation.error)
                self.assertIsNone(mission.navigation.location)
                self.assertEqual(drive.current, (0, 0))

    def test_stop_while_pivoting_cancels_drive_and_latches_mission(self):
        mission, drive, _ = run_demo("stop", verbose=False)
        self.assertEqual(mission.state, Mission.STOPPED)
        self.assertTrue(any(left * right < 0 for left, right in drive.commands))
        self.assertIsNone(mission.navigation.location)
        self.assertEqual(drive.current, (0, 0))
        commands = len(drive.commands)
        self.assertEqual(mission.tick(start=True), Mission.STOPPED)
        self.assertEqual(len(drive.commands), commands)

    def test_payload_loss_or_missing_feedback_during_drive_stops_before_next_command(self):
        cases = (("payload_lost", "payload lost during transport"),
                 ("payload_feedback_unavailable", "payload feedback unavailable during transport"))
        for scenario, reason in cases:
            with self.subTest(scenario=scenario):
                mission, drive, _ = run_demo(scenario, verbose=False)
                self.assertEqual((mission.state, mission.delivery_count), (Mission.FAULT, 0))
                self.assertIn(reason, mission.error)
                self.assertIsNone(mission.navigation.location)
                self.assertEqual(mission.cargo.actuator.commands, ["demo_close", "demo_carry"])
                self.assertGreaterEqual(mission.cargo.actuator.stops, 1)

                boundary = mission.cargo.verifier.inputs.commands_at_failure
                self.assertIsNotNone(boundary)
                self.assertNotEqual(drive.commands[boundary - 1], (0, 0))
                self.assertEqual(drive.current, (0, 0))
                self.assertTrue(all(command == (0, 0) for command in drive.commands[boundary:]))
                before_restart = len(drive.commands)
                self.assertEqual(mission.tick(start=True), Mission.FAULT)
                self.assertEqual(len(drive.commands), before_restart)
                self.assertEqual(mission.cargo.actuator.commands, ["demo_close", "demo_carry"])

    def test_payload_loss_after_second_arrival_prevents_drop_and_preserves_first_delivery(self):
        mission, drive, _ = run_demo("payload_lost_at_depot", verbose=False)
        self.assertEqual((mission.state, mission.delivery_count), (Mission.FAULT, 1))
        self.assertIn("payload lost before unloading", mission.error)
        self.assertEqual(mission.navigation.location,
                         mission.plan.depot_for(mission.plan.pickups[1], SOUTH))
        expected = ["demo_close", "demo_carry", "demo_place", "demo_open", "demo_close", "demo_carry"]
        self.assertEqual(mission.cargo.actuator.commands, expected)
        self.assertGreaterEqual(mission.cargo.actuator.stops, 1)
        boundary = mission.cargo.verifier.inputs.commands_at_failure
        self.assertIsNotNone(boundary)
        self.assertEqual(drive.commands[boundary - 1], (0, 0))
        self.assertEqual(drive.current, (0, 0))
        before_restart = len(drive.commands)
        self.assertEqual(mission.tick(start=True), Mission.FAULT)
        self.assertEqual(len(drive.commands), before_restart)
        self.assertEqual(mission.cargo.actuator.commands, expected)

    def test_five_minute_mission_guard_stops_valid_but_unfinished_travel(self):
        mission, drive, clock = run_demo("run_timeout", verbose=False)
        self.assertEqual(mission.state, Mission.FAULT)
        self.assertEqual(mission.error, "run timeout")
        self.assertEqual(clock.now_ms(), 300000)
        self.assertEqual(drive.current, (0, 0))


if __name__ == "__main__":
    unittest.main()
