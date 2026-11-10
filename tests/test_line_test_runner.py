"""Test the standalone line test with scripted arrival and stop inputs."""

import unittest

from interfaces import ARRIVED, ERROR, RUNNING
from line_test_1116.route import FINISH, LOADING, RACK
from line_test_1116.runner import LineTestMission
from main import run
from tools.simulate import ManualClock


class Navigation:
    def __init__(self):
        self.targets = []
        self.status = RUNNING
        self.error = None
        self.updates = 0
        self.stops = 0
        self.stop_error = None
        self.moving = False

    def start(self, target):
        self.targets.append(target)
        self.status = RUNNING
        self.moving = True

    def update(self):
        self.updates += 1
        if self.status == ARRIVED:
            self.moving = False
        return self.status

    def stop(self):
        self.stops += 1
        self.moving = False
        if self.stop_error:
            raise self.stop_error


class Indicators:
    def __init__(self):
        self.states = []
        self.updates = 0
        self.stops = 0
        self.stop_error = None

    def set_state(self, state, polarity):
        self.states.append((state, polarity))

    def update(self):
        self.updates += 1

    def stop(self):
        self.stops += 1
        if self.stop_error:
            raise self.stop_error


class WrappedClock(ManualClock):
    def now_ms(self):
        return self.value % 1024

    def diff_ms(self, newer, older):
        return (newer - older + 512) % 1024 - 512


class LineTestRunnerTests(unittest.TestCase):
    def setUp(self):
        self.navigation = Navigation()
        self.indicators = Indicators()
        self.clock = ManualClock()
        self.start_checks = 0
        self.start_confirmed = True
        self.mission = self.make_mission()

    def make_mission(self, **overrides):
        timings = {"pickup_pause_ms": 20, "unload_pause_ms": 25,
                   "leg_timeout_ms": 50, "run_timeout_ms": 300}
        timings.update(overrides)
        return LineTestMission(self.navigation, self.indicators, self.clock,
                               self.start_ready, **timings)

    def start_ready(self):
        self.start_checks += 1
        return self.start_confirmed

    def arrive(self):
        self.navigation.status = ARRIVED
        return self.mission.tick()

    def test_waiting_and_full_sequence_use_one_start_and_three_observed_arrivals(self):
        mission = self.mission
        self.assertEqual(self.indicators.updates, 0)
        self.assertEqual(self.navigation.targets, [])
        self.assertEqual(mission.tick(), mission.WAIT_FOR_START)
        self.assertEqual(self.indicators.updates, 1)
        self.assertEqual(self.start_checks, 0)

        self.assertEqual(mission.tick(start=True), mission.GO_TO_PICKUP)
        self.clock.advance(21)
        self.assertEqual(mission.tick(start=True), mission.GO_TO_PICKUP)
        self.assertEqual(self.navigation.targets, [RACK])
        self.assertEqual(self.arrive(), mission.PICK)
        self.assertFalse(self.navigation.moving)
        updates = self.navigation.updates
        self.clock.advance(19)
        self.assertEqual(mission.tick(), mission.PICK)
        self.assertEqual(self.navigation.updates, updates)
        self.clock.advance(1)
        self.assertEqual(mission.tick(), mission.GO_TO_DEPOT)
        self.assertEqual(self.navigation.targets, [RACK, LOADING])

        self.clock.advance(25)
        self.assertEqual(mission.tick(), mission.GO_TO_DEPOT)
        self.assertEqual(self.arrive(), mission.DROP)
        self.assertFalse(self.navigation.moving)
        self.clock.advance(24)
        self.assertEqual(mission.tick(), mission.DROP)
        self.clock.advance(1)
        self.assertEqual(mission.tick(), mission.RETURN)
        self.assertEqual(self.navigation.targets, [RACK, LOADING, FINISH])
        self.assertEqual(mission.tick(), mission.RETURN)
        self.assertEqual(self.arrive(), mission.DONE)
        self.assertTrue(mission.is_terminal())
        self.assertEqual(self.start_checks, 1)
        self.assertEqual(self.indicators.states, [(state, None) for state in (
            mission.GO_TO_PICKUP, mission.PICK, mission.GO_TO_DEPOT, mission.DROP,
            mission.RETURN)])
        mission.stop()
        self.assertEqual(mission.tick(start=True), mission.DONE)
        self.assertEqual((self.navigation.stops, self.indicators.stops), (1, 1))

    def test_stop_precedes_start_and_latches_without_checking_pose(self):
        mission = self.mission
        self.assertEqual(mission.tick(start=True, stop=True), mission.STOPPED)
        self.assertEqual(mission.tick(start=True), mission.STOPPED)
        self.assertTrue(mission.is_terminal())
        self.assertEqual(self.start_checks, 0)
        self.assertEqual(self.navigation.targets, [])
        self.assertEqual((self.navigation.stops, self.indicators.stops), (1, 1))

    def test_stop_during_due_pickup_pause_suppresses_next_leg(self):
        mission = self.mission
        mission.tick(start=True)
        self.arrive()
        self.clock.advance(20)
        self.assertEqual(mission.tick(start=True, stop=True), mission.STOPPED)
        self.assertEqual(mission.tick(start=True), mission.STOPPED)
        self.assertEqual(self.navigation.targets, [RACK])
        self.assertEqual((self.navigation.stops, self.indicators.stops), (1, 1))

    def test_unconfirmed_or_non_boolean_start_faults_without_starting_navigation(self):
        for value in (False, None, 1):
            with self.subTest(value=value):
                self.start_confirmed = value
                mission = self.make_mission()
                self.assertEqual(mission.tick(start=True), mission.FAULT)
                self.assertIn("start pose", mission.error)
                self.assertEqual(mission.tick(start=True), mission.FAULT)
        self.assertEqual(self.start_checks, 3)
        self.assertEqual(self.navigation.targets, [])
        self.assertEqual((self.navigation.stops, self.indicators.stops), (3, 3))

    def test_leg_timeout_faults_even_if_late_arrival_is_available(self):
        mission = self.mission
        mission.tick(start=True)
        self.clock.advance(50)
        self.assertEqual(self.arrive(), mission.FAULT)
        self.assertIn("navigation timeout", mission.error)
        self.assertEqual(self.navigation.updates, 0)
        self.assertEqual(self.navigation.targets, [RACK])
        self.assertFalse(self.navigation.moving)

    def test_run_timeout_applies_during_pause(self):
        mission = self.make_mission(run_timeout_ms=15)
        mission.tick(start=True)
        self.navigation.status = ARRIVED
        self.assertEqual(mission.tick(), mission.PICK)
        self.clock.advance(15)
        self.assertEqual(mission.tick(), mission.FAULT)
        self.assertIn("run timeout", mission.error)
        self.assertEqual(self.navigation.targets, [RACK])

    def test_pause_deadline_uses_wrap_safe_clock(self):
        self.clock = WrappedClock(1018)
        self.mission = self.make_mission()
        self.mission.tick(start=True)
        self.clock.advance(2)
        self.assertEqual(self.arrive(), self.mission.PICK)
        self.clock.advance(19)
        self.assertEqual(self.mission.tick(), self.mission.PICK)
        self.clock.advance(1)
        self.assertEqual(self.mission.tick(), self.mission.GO_TO_DEPOT)

    def test_navigation_failure_preserves_reason_and_attempts_both_shutdowns(self):
        mission = self.mission
        self.navigation.stop_error = OSError("drive stop failed")
        self.indicators.stop_error = OSError("LED stop failed")
        mission.tick(start=True)
        self.navigation.status = ERROR
        self.navigation.error = "path blocked"
        self.assertEqual(mission.tick(), mission.FAULT)
        self.assertIn("path blocked", mission.error)
        self.assertEqual(mission.cleanup_errors, ["navigation: drive stop failed",
                                                  "indicators: LED stop failed"])
        self.assertEqual((self.navigation.stops, self.indicators.stops), (1, 1))

    def test_failed_manual_shutdown_is_reported_as_fault(self):
        self.indicators.stop_error = OSError("LED stop failed")
        self.mission.stop()
        self.assertEqual(self.mission.state, self.mission.FAULT)
        self.assertEqual(self.mission.error, "shutdown failed")
        self.assertEqual(self.mission.cleanup_errors, ["indicators: LED stop failed"])
        self.assertEqual((self.navigation.stops, self.indicators.stops), (1, 1))

    def test_main_run_button_exception_stops_active_navigation(self):
        class Buttons:
            def __init__(self):
                self.called = False

            def read(self):
                if self.called:
                    raise OSError("button unavailable")
                self.called = True
                return True, False

        with self.assertRaisesRegex(OSError, "button unavailable"):
            run(self.mission, Buttons(), self.clock)
        self.assertEqual(self.navigation.targets, [RACK])
        self.assertFalse(self.navigation.moving)
        self.assertEqual(self.mission.state, self.mission.STOPPED)
        self.assertEqual((self.navigation.stops, self.indicators.stops), (1, 1))

    def test_timing_parameters_require_positive_integers(self):
        for key, value in (("pickup_pause_ms", 0), ("unload_pause_ms", -1),
                           ("leg_timeout_ms", 1.5), ("run_timeout_ms", True)):
            with self.subTest(key=key), self.assertRaises(ValueError):
                self.make_mission(**{key: value})


if __name__ == "__main__":
    unittest.main()
