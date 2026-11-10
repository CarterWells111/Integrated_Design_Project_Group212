"""Sensor-event contract tests; synthetic observations, no physical route."""

import unittest

from interfaces import ARRIVED, DONE, ERROR, RUNNING
from drivers.simulated import SimulatedMotion as ScriptedMotion
from navigation import EventNavigation
from tools.simulate import ManualClock
from test_mission import make_mission, finish as finish_mission
from mission import Mission


def observation(line=True, branches=None, marker=None, blocked=False):
    return {"line_visible": line, "branches": branches,
            "marker": marker, "blocked": blocked}


def make_nav(frames, steps=None, **kwargs):
    motion = ScriptedMotion(frames)
    clock = ManualClock()
    steps = steps if steps is not None else (("JUNCTION", "LEFT"), ("MARKER", "pickup"))
    nav = EventNavigation({("home", "pickup"): steps}, motion, clock,
                          initial_location="home", **kwargs)
    return nav, motion, clock


def finish(nav, clock, max_ticks=100):
    for _ in range(max_ticks):
        status = nav.update()
        if status != RUNNING:
            return status
        clock.advance(20)
    raise AssertionError("navigation did not finish")


class EventNavigationTests(unittest.TestCase):
    def test_return_route_must_use_the_motion_parking_marker(self):
        motion = ScriptedMotion([])
        motion.home_marker = "fully_parked"
        routes = {("depot", "home"): (("MARKER", "start_aligned"),)}
        with self.assertRaisesRegex(ValueError, "parking marker"):
            EventNavigation(routes, motion, ManualClock(), "home")
        self.assertEqual(motion.stops, 0)

    def test_mutated_return_route_is_rechecked_before_start(self):
        motion = ScriptedMotion([observation(), observation(marker="depot")])
        motion.home_marker = "fully_parked"
        return_steps = [("MARKER", "fully_parked")]
        routes = {("home", "depot"): (("MARKER", "depot"),), ("depot", "home"): return_steps}
        clock = ManualClock()
        nav = EventNavigation(routes, motion, clock, "home", event_confirmations=1)
        nav.start("depot")
        self.assertEqual(finish(nav, clock), ARRIVED)
        return_steps[0] = ("MARKER", "start_aligned")
        actions = motion.follows, motion.stops
        with self.assertRaisesRegex(ValueError, "parking marker"):
            nav.start("home")
        self.assertEqual((motion.follows, motion.stops), actions)

    def test_stationary_feedback_must_follow_marker_stop(self):
        frames = [dict(observation(), stationary=False),
                  dict(observation(marker="pickup"), stationary=True),
                  dict(observation(marker="pickup"), stationary=False),
                  dict(observation(marker="pickup"), stationary=True)]
        nav, _, clock = make_nav(frames, steps=(("MARKER", "pickup"),), event_confirmations=1)
        nav.start("pickup")
        for _ in range(3):
            self.assertEqual(nav.update(), RUNNING)
            clock.advance(20)
        self.assertEqual(nav.update(), ARRIVED)

    def test_one_marker_clear_flicker_does_not_prove_departure(self):
        frames = ([observation(marker="pickup")] * 2 + [observation()]
                  + [observation(marker="pickup")] * 2
                  + [observation()] * 2 + [observation(marker="pickup")] * 2)
        nav, _, clock = make_nav(frames, steps=(("MARKER", "pickup"),))
        nav.start("pickup")
        for _ in range(5):
            self.assertEqual(nav.update(), RUNNING)
            clock.advance(20)
        self.assertEqual(finish(nav, clock), ARRIVED)

    def test_checkpoint_on_junction_does_not_recount_that_junction(self):
        junction = observation(branches=("LEFT", "STRAIGHT"), marker="checkpoint")
        frames = ([observation()] * 2 + [junction] * 10
                  + [observation()] * 2
                  + [observation(branches=("LEFT", "STRAIGHT"))] * 2
                  + [observation()] * 3 + [observation(marker="pickup")] * 2)
        steps = (("MARKER", "checkpoint"), ("JUNCTION", "LEFT"), ("MARKER", "pickup"))
        nav, motion, clock = make_nav(frames, steps)
        nav.start("pickup")
        for _ in range(8):
            self.assertEqual(nav.update(), RUNNING)
            clock.advance(20)
        self.assertEqual(motion.turns, [])
        self.assertEqual(finish(nav, clock), ARRIVED)
        self.assertEqual(motion.turns, ["LEFT"])

    def test_lost_line_samples_cannot_rearm_the_same_junction(self):
        junction = observation(branches=("LEFT", "RIGHT"))
        frames = ([observation()] * 2 + [junction] * 3
                  + [observation(line=False)] * 2 + [junction] * 2
                  + [observation()] * 2 + [junction] * 2
                  + [observation()] * 3 + [observation(marker="pickup")] * 2)
        steps = (("JUNCTION", "LEFT"), ("JUNCTION", "RIGHT"), ("MARKER", "pickup"))
        nav, motion, clock = make_nav(frames, steps)
        nav.start("pickup")
        for _ in range(9):
            self.assertEqual(nav.update(), RUNNING)
            clock.advance(20)
        self.assertEqual(motion.turns, ["LEFT"])
        self.assertEqual(finish(nav, clock), ARRIVED)
        self.assertEqual(motion.turns, ["LEFT", "RIGHT"])

    def test_arrival_already_present_when_turn_finishes_is_accepted(self):
        frames = ([observation()] * 2 + [observation(branches=("LEFT",))] * 2
                  + [observation(marker="pickup")] * 10)
        nav, motion, clock = make_nav(frames, step_timeout_ms=200)
        nav.start("pickup")
        self.assertEqual(finish(nav, clock), ARRIVED)
        self.assertEqual(motion.follows, 2)

    def test_mission_integrates_without_metric_field_inputs(self):
        pairs = (("home", "pickup_low"), ("pickup_low", "low_left"),
                 ("low_left", "pickup_high"), ("pickup_high", "high_right"),
                 ("high_right", "home"))
        routes = {pair: (("MARKER", pair[1]),) for pair in pairs}
        for length in (2, 12):
            with self.subTest(length=length):
                frames = []
                for _, target in pairs:
                    frames.extend([observation()] * length)
                    frames.extend([observation(marker=target)] * 2)
                clock = ManualClock()
                nav = EventNavigation(routes, ScriptedMotion(frames), clock, "home")
                mission, _, _, _, _ = make_mission(navigation=nav, clock=clock)
                self.assertEqual(finish_mission(mission, clock), Mission.DONE)
                self.assertEqual(mission.delivery_count, 2)
                self.assertEqual(nav.location, "home")

    def test_same_route_handles_different_segment_lengths(self):
        for ticks in (2, 20):
            with self.subTest(ticks=ticks):
                frames = ([observation()] * ticks
                          + [observation(branches=("LEFT", "STRAIGHT"))] * 2
                          + [observation()] * ticks
                          + [observation(marker="pickup")] * 2)
                nav, motion, clock = make_nav(frames)
                nav.start("pickup")
                self.assertEqual(finish(nav, clock), ARRIVED)
                self.assertEqual(motion.turns, ["LEFT"])
                self.assertEqual(nav.location, "pickup")

    def test_lingering_junction_is_counted_once(self):
        frames = ([observation()] * 2
                  + [observation(branches=("LEFT", "STRAIGHT"))] * 10
                  + [observation()] * 2
                  + [observation(branches=("RIGHT", "STRAIGHT"))] * 2
                  + [observation()] * 2
                  + [observation(marker="pickup")] * 2)
        steps = (("JUNCTION", "LEFT"), ("JUNCTION", "RIGHT"), ("MARKER", "pickup"))
        nav, motion, clock = make_nav(frames, steps)
        nav.start("pickup")
        self.assertEqual(finish(nav, clock), ARRIVED)
        self.assertEqual(motion.turns, ["LEFT", "RIGHT"])

    def test_junction_present_at_start_must_clear_before_counting(self):
        frames = ([observation(branches=("LEFT", "STRAIGHT"))] * 3
                  + [observation()] * 2
                  + [observation(branches=("LEFT", "STRAIGHT"))] * 2
                  + [observation()] * 2 + [observation(marker="pickup")] * 2)
        nav, motion, clock = make_nav(frames)
        nav.start("pickup")
        for _ in range(3):
            self.assertEqual(nav.update(), RUNNING)
            clock.advance(20)
        self.assertEqual(motion.turns, [])
        self.assertEqual(finish(nav, clock), ARRIVED)

    def test_one_noisy_junction_sample_does_not_turn(self):
        nav, motion, clock = make_nav([observation(), observation(),
                                      observation(branches=("LEFT",)), observation()])
        nav.start("pickup")
        for _ in range(4):
            nav.update()
            clock.advance(20)
        self.assertEqual(motion.turns, [])
        self.assertEqual(nav.status, RUNNING)

    def test_unavailable_branch_fails_instead_of_guessing(self):
        nav, motion, clock = make_nav([observation(), observation(),
                                      observation(branches=("RIGHT",)),
                                      observation(branches=("RIGHT",))])
        nav.start("pickup")
        self.assertEqual(finish(nav, clock), ERROR)
        self.assertEqual(motion.turns, [])
        self.assertIsNone(nav.location)

    def test_unexpected_junction_is_not_silently_treated_as_straight(self):
        nav, motion, clock = make_nav(
            [observation(), observation(), observation(branches=("LEFT", "STRAIGHT")),
             observation(branches=("LEFT", "STRAIGHT"))],
            steps=(("MARKER", "pickup"),))
        nav.start("pickup")
        self.assertEqual(finish(nav, clock), ERROR)
        self.assertEqual(motion.turns, [])

    def test_transient_line_loss_stops_then_resumes_on_observation(self):
        nav, motion, clock = make_nav(
            [observation(), observation(line=False), observation(), observation(),
             observation(marker="pickup"), observation(marker="pickup")],
            steps=(("MARKER", "pickup"),))
        nav.start("pickup")
        self.assertEqual(finish(nav, clock), ARRIVED)
        self.assertGreaterEqual(motion.stops, 2)

    def test_persistent_line_loss_times_out(self):
        nav, motion, clock = make_nav([observation(line=False)], lost_line_timeout_ms=40)
        nav.start("pickup")
        self.assertEqual(finish(nav, clock), ERROR)
        self.assertIn("line lost", nav.error)
        self.assertEqual(motion.turns, [])

    def test_blocked_path_stops_immediately(self):
        nav, motion, _ = make_nav([observation(blocked=True)])
        nav.start("pickup")
        self.assertEqual(nav.update(), ERROR)
        self.assertEqual(motion.follows, 0)
        self.assertEqual(motion.stops, 1)

    def test_turn_completes_by_feedback_and_has_a_timeout(self):
        nav, motion, clock = make_nav(
            [observation(), observation()] + [observation(branches=("LEFT",))] * 10,
            turn_timeout_ms=40)
        motion.turn_ticks = 100
        nav.start("pickup")
        self.assertEqual(finish(nav, clock), ERROR)
        self.assertIn("turn timeout", nav.error)

    def test_a_late_junction_gets_its_own_turn_feedback_window(self):
        nav, motion, clock = make_nav(
            [observation()] * 8 + [observation(branches=("LEFT",))] * 2
            + [observation()] * 6 + [observation(marker="pickup")] * 2,
            step_timeout_ms=200, turn_timeout_ms=200)
        motion.turn_ticks = 4
        nav.start("pickup")
        self.assertEqual(finish(nav, clock), ARRIVED)
        self.assertEqual(motion.turns, ["LEFT"])

    def test_missing_destination_event_cannot_arrive_on_elapsed_time(self):
        nav, _, clock = make_nav([observation()], steps=(("MARKER", "pickup"),),
                                  step_timeout_ms=40)
        nav.start("pickup")
        self.assertEqual(finish(nav, clock), ERROR)
        self.assertIn("step timeout", nav.error)

    def test_stopping_mid_route_invalidates_location_and_blocks_restart(self):
        nav, motion, _ = make_nav([observation()])
        nav.start("pickup")
        nav.stop()
        self.assertIsNone(nav.location)
        self.assertEqual(nav.update(), ERROR)
        with self.assertRaises(RuntimeError):
            nav.start("pickup")
        self.assertEqual(motion.turns, [])

    def test_unknown_route_is_rejected_without_actuation(self):
        nav, motion, _ = make_nav([])
        with self.assertRaises(ValueError):
            nav.start("unknown")
        self.assertEqual(motion.follows, 0)
        self.assertEqual(motion.turns, [])

    def test_sensor_exception_stops_and_invalidates_location(self):
        nav, motion, _ = make_nav([])

        def failed_observation():
            raise OSError("synthetic sensor failure")

        motion.observe = failed_observation
        nav.start("pickup")
        self.assertEqual(nav.update(), ERROR)
        self.assertIsNone(nav.location)
        self.assertEqual(motion.stops, 1)

    def test_explicit_uturn_uses_feedback_before_next_marker(self):
        nav, motion, clock = make_nav(
            [observation()] * 4 + [observation(marker="pickup")] * 2,
            steps=(("MANEUVER", "UTURN"), ("MARKER", "pickup")))
        nav.start("pickup")
        self.assertEqual(finish(nav, clock), ARRIVED)
        self.assertEqual(motion.turns, ["UTURN"])


if __name__ == "__main__":
    unittest.main()
