"""Desktop behavioural tests. No physical hardware is exercised."""

import unittest

from config import Limits, MissionPlan
from drivers.simulated import SimulatedCargo, SimulatedIndicators, SimulatedNavigation
from interfaces import ARRIVED, DONE, EMPTY, ERROR, NORTH, RUNNING, SOUTH, UNKNOWN
from mission import Mission
from tools.simulate import ManualClock


def make_mission(readings=(NORTH, SOUTH), navigation=None, cargo=None,
                 indicators=None, clock=None, limits=None, max_deliveries=2):
    plan = MissionPlan(
        ("pickup_low", "pickup_high"),
        {
            ("pickup_low", NORTH): "low_left",
            ("pickup_low", SOUTH): "low_right",
            ("pickup_high", NORTH): "high_left",
            ("pickup_high", SOUTH): "high_right",
        },
        "home", max_deliveries=max_deliveries,
    )
    nav = navigation if navigation is not None else SimulatedNavigation()
    load = cargo if cargo is not None else SimulatedCargo(readings)
    lamps = indicators if indicators is not None else SimulatedIndicators()
    timer = clock if clock is not None else ManualClock()
    mission = Mission(nav, load, lamps, timer, plan, limits or Limits())
    return mission, nav, load, lamps, timer


def finish(mission, clock, max_ticks=500):
    mission.tick(start=True)
    for _ in range(max_ticks):
        if mission.is_terminal():
            return mission.state
        clock.advance(20)
        mission.tick()
    raise AssertionError("mission did not finish within bounded simulation")


class MissionBehaviourTests(unittest.TestCase):
    def test_indicators_are_serviced_while_waiting_for_start(self):
        mission, nav, _, lamps, _ = make_mission()
        mission.tick()
        mission.tick()
        self.assertEqual(lamps.update_calls, 2)
        self.assertEqual(nav.targets, [])

    def test_indicator_failure_stops_navigation_and_cargo(self):
        lamps = SimulatedIndicators()

        def broken_update():
            raise OSError("synthetic indicator failure")

        lamps.update = broken_update
        mission, nav, cargo, _, _ = make_mission(indicators=lamps)
        mission.tick(start=True)
        self.assertEqual(mission.state, Mission.FAULT)
        self.assertEqual(nav.targets, [])
        self.assertEqual(nav.stop_calls, 1)
        self.assertEqual(cargo.stop_calls, 1)

    def test_waits_for_start_without_commanding_movement(self):
        mission, nav, cargo, _, clock = make_mission()
        for _ in range(5):
            mission.tick()
            clock.advance(20)
        self.assertEqual(mission.state, Mission.WAIT_FOR_START)
        self.assertEqual(nav.targets, [])
        self.assertEqual(cargo.actions, [])

    def test_two_polarities_preserve_pickup_level_and_return_home(self):
        mission, nav, cargo, _, clock = make_mission()
        self.assertEqual(finish(mission, clock), Mission.DONE)
        self.assertEqual(nav.targets,
                         ["pickup_low", "low_left", "pickup_high", "high_right", "home"])
        self.assertEqual(cargo.actions, ["PICK", "DROP", "PICK", "DROP"])
        self.assertEqual(mission.delivery_count, 2)
        self.assertEqual(nav.stop_calls, 1)
        self.assertEqual(cargo.stop_calls, 1)

    def test_empty_pickup_is_skipped_without_grabbing(self):
        mission, nav, cargo, _, clock = make_mission((EMPTY, SOUTH))
        self.assertEqual(finish(mission, clock), Mission.DONE)
        self.assertEqual(nav.targets, ["pickup_low", "pickup_high", "high_right", "home"])
        self.assertEqual(cargo.actions, ["PICK", "DROP"])
        self.assertEqual(mission.delivery_count, 1)

    def test_unknown_reading_is_retried_at_intervals_and_then_skipped(self):
        limits = Limits(inspect_attempts=3, inspect_interval_ms=100)
        mission, nav, cargo, _, clock = make_mission(
            (UNKNOWN, UNKNOWN, UNKNOWN, SOUTH), limits=limits)
        self.assertEqual(finish(mission, clock), Mission.DONE)
        self.assertEqual(cargo.inspect_calls, 4)
        self.assertNotIn("low_left", nav.targets)
        self.assertNotIn("low_right", nav.targets)
        self.assertEqual(mission.skipped, [("pickup_low", UNKNOWN)])

    def test_unknown_reading_can_recover_without_changing_pickup(self):
        mission, nav, cargo, _, clock = make_mission((UNKNOWN, NORTH, SOUTH))
        self.assertEqual(finish(mission, clock), Mission.DONE)
        self.assertIn("low_left", nav.targets)
        self.assertEqual(mission.delivery_count, 2)

    def test_stop_takes_precedence_over_start_and_is_latched(self):
        mission, nav, cargo, _, clock = make_mission()
        mission.tick(start=True, stop=True)
        self.assertEqual(mission.state, Mission.STOPPED)
        for _ in range(3):
            clock.advance(20)
            mission.tick(start=True)
        self.assertEqual(nav.targets, [])
        self.assertEqual(cargo.actions, [])

    def test_stop_interrupts_pickup_without_driving_to_depot(self):
        mission, nav, cargo, _, clock = make_mission(
            cargo=SimulatedCargo((NORTH, SOUTH), action_ticks=100))
        mission.tick(start=True)
        for _ in range(10):
            clock.advance(20)
            mission.tick()
            if mission.state == Mission.PICK:
                break
        self.assertEqual(mission.state, Mission.PICK)
        mission.tick(stop=True)
        for _ in range(20):
            clock.advance(20)
            mission.tick(start=True)
        self.assertEqual(mission.state, Mission.STOPPED)
        self.assertEqual(nav.targets, ["pickup_low"])
        self.assertEqual(cargo.actions, ["PICK"])
        self.assertEqual(mission.delivery_count, 0)

    def test_navigation_timeout_cancels_both_subsystems(self):
        mission, nav, cargo, _, clock = make_mission(
            navigation=SimulatedNavigation(travel_ticks=100),
            limits=Limits(navigation_timeout_ms=40))
        self.assertEqual(finish(mission, clock), Mission.FAULT)
        self.assertIn("navigation timeout", mission.error)
        self.assertEqual(nav.stop_calls, 1)
        self.assertEqual(cargo.stop_calls, 1)

    def test_grabber_timeout_does_not_count_a_delivery(self):
        mission, _, _, _, clock = make_mission(
            cargo=SimulatedCargo((NORTH, SOUTH), action_ticks=100),
            limits=Limits(cargo_timeout_ms=40))
        self.assertEqual(finish(mission, clock), Mission.FAULT)
        self.assertIn("cargo timeout", mission.error)
        self.assertEqual(mission.delivery_count, 0)

    def test_navigation_error_and_invalid_status_fail_closed(self):
        for result in (ERROR, "UNEXPECTED_STATUS"):
            with self.subTest(result=result):
                nav = SimulatedNavigation()
                nav.update = lambda: result
                mission, _, cargo, _, clock = make_mission(navigation=nav)
                self.assertEqual(finish(mission, clock), Mission.FAULT)
                self.assertEqual(cargo.actions, [])

    def test_cargo_error_and_invalid_status_fail_closed(self):
        for result in (ERROR, "UNEXPECTED_STATUS"):
            with self.subTest(result=result):
                cargo = SimulatedCargo((NORTH, SOUTH))
                cargo.update = lambda: result
                mission, nav, _, _, clock = make_mission(cargo=cargo)
                self.assertEqual(finish(mission, clock), Mission.FAULT)
                self.assertEqual(nav.targets, ["pickup_low"])
                self.assertEqual(mission.delivery_count, 0)

    def test_invalid_polarity_is_not_guessed(self):
        mission, _, cargo, _, clock = make_mission(("INVALID", SOUTH))
        self.assertEqual(finish(mission, clock), Mission.FAULT)
        self.assertEqual(cargo.actions, [])

    def test_delivery_quota_returns_before_visiting_next_pickup(self):
        mission, nav, _, _, clock = make_mission(max_deliveries=1)
        self.assertEqual(finish(mission, clock), Mission.DONE)
        self.assertEqual(nav.targets, ["pickup_low", "low_left", "home"])

    def test_overall_timeout_does_not_require_state_timeout(self):
        mission, _, _, _, clock = make_mission(
            navigation=SimulatedNavigation(travel_ticks=100),
            limits=Limits(run_timeout_ms=40, navigation_timeout_ms=1000))
        self.assertEqual(finish(mission, clock), Mission.FAULT)
        self.assertIn("run timeout", mission.error)

    def test_adapter_exception_stops_other_subsystems(self):
        nav = SimulatedNavigation()

        def broken_update():
            raise OSError("synthetic device failure")

        nav.update = broken_update
        mission, _, cargo, _, clock = make_mission(navigation=nav)
        self.assertEqual(finish(mission, clock), Mission.FAULT)
        self.assertIn("synthetic device failure", mission.error)
        self.assertEqual(cargo.stop_calls, 1)

    def test_cleanup_attempts_cargo_and_indicators_when_navigation_stop_fails(self):
        nav = SimulatedNavigation()

        def broken_stop():
            raise OSError("synthetic stop failure")

        nav.stop = broken_stop
        mission, _, cargo, lamps, _ = make_mission(navigation=nav)
        mission.tick(stop=True)
        self.assertEqual(mission.state, Mission.FAULT)
        self.assertEqual(cargo.stop_calls, 1)
        self.assertEqual(lamps.stop_calls, 1)
        self.assertTrue(mission.cleanup_errors)

    def test_timeouts_use_clock_difference_across_tick_wrap(self):
        class WrappingClock(ManualClock):
            def now_ms(self):
                return self.value % 1024

            def diff_ms(self, newer, older):
                return (newer - older + 512) % 1024 - 512

        clock = WrappingClock(1010)
        mission, _, _, _, _ = make_mission(
            clock=clock, navigation=SimulatedNavigation(travel_ticks=100),
            limits=Limits(navigation_timeout_ms=40, run_timeout_ms=300))
        self.assertEqual(finish(mission, clock), Mission.FAULT)
        self.assertIn("navigation timeout", mission.error)

    def test_repeated_start_does_not_reset_active_route_or_timer(self):
        mission, nav, _, _, clock = make_mission(
            navigation=SimulatedNavigation(travel_ticks=100),
            limits=Limits(navigation_timeout_ms=40))
        mission.tick(start=True)
        clock.advance(20)
        mission.tick(start=True)
        clock.advance(20)
        mission.tick(start=True)
        self.assertEqual(mission.state, Mission.FAULT)
        self.assertEqual(nav.targets, ["pickup_low"])


class ConfigurationTests(unittest.TestCase):
    def test_every_pickup_needs_both_destination_mappings(self):
        with self.assertRaises(ValueError):
            MissionPlan(("pickup",), {("pickup", NORTH): "left"}, "home")

    def test_timeouts_and_retry_limits_must_be_positive(self):
        for settings in ({"inspect_attempts": 0}, {"inspect_interval_ms": 0},
                         {"navigation_timeout_ms": -1}, {"cargo_timeout_ms": 0},
                         {"run_timeout_ms": 0}):
            with self.subTest(settings=settings), self.assertRaises(ValueError):
                Limits(**settings)


if __name__ == "__main__":
    unittest.main()
