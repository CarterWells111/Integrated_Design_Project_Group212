"""Mission integration with the new A controllers and synthetic port data."""

import unittest

from interfaces import EMPTY, ERROR, NORTH, UNKNOWN
from mission import Mission
from tools.simulate_cargo import build_demo, run_demo


class CargoIntegrationTests(unittest.TestCase):
    def test_new_controllers_complete_two_deliveries_and_return(self):
        mission, actuator, outputs = run_demo(verbose=False)
        self.assertEqual(mission.state, Mission.DONE)
        self.assertEqual(mission.delivery_count, 2)
        self.assertEqual(mission.navigation.targets,
                         ["demo_low", "demo_low_left", "demo_high", "demo_high_right", "demo_home"])
        self.assertEqual(actuator.commands, ["demo_close", "demo_carry", "demo_place", "demo_open"] * 2)
        self.assertIn((True, False, True), outputs.frames)
        self.assertIn((False, True, True), outputs.frames)
        self.assertEqual(outputs.frames[-1], (False, False, False))
        self.assertTrue(all(not (r and g) for r, g, _ in outputs.frames))

    def test_empty_is_skipped_and_transient_noise_can_recover(self):
        empty, _, _ = run_demo("empty", verbose=False)
        self.assertEqual(empty.state, Mission.DONE)
        self.assertEqual(empty.delivery_count, 1)
        self.assertEqual(empty.skipped, [("demo_low", EMPTY)])
        noisy, _, _ = run_demo("noise", verbose=False)
        self.assertEqual(noisy.state, Mission.DONE)
        self.assertEqual(noisy.delivery_count, 2)

    def test_uncertain_hall_is_skipped_as_unknown_not_empty(self):
        mission, _, _ = run_demo("unknown", verbose=False)
        self.assertEqual(mission.state, Mission.DONE)
        self.assertEqual(mission.skipped, [("demo_low", UNKNOWN)])
        self.assertEqual(mission.delivery_count, 1)

    def test_mid_pick_stop_holds_without_opening_and_keeps_polarity(self):
        mission, actuator, outputs = run_demo("stop", verbose=False)
        self.assertEqual(mission.state, Mission.STOPPED)
        self.assertIsNone(mission.cargo.holding)
        self.assertEqual(actuator.commands, ["demo_close"])
        self.assertEqual(outputs.frames[-1], (True, False, False))
        mission.tick(start=True)
        self.assertEqual(mission.state, Mission.STOPPED)

    def test_stall_and_missing_grip_feedback_cannot_start_depot_travel(self):
        for scenario in ("stalled", "no_feedback"):
            mission, actuator, _ = run_demo(scenario, verbose=False)
            self.assertEqual(mission.state, Mission.FAULT)
            self.assertEqual(mission.delivery_count, 0)
            self.assertEqual(mission.navigation.targets, ["demo_low"])
            self.assertIn("timeout", mission.error)
            self.assertGreaterEqual(actuator.stops, 1)

    def test_release_not_confirmed_cannot_increment_delivery(self):
        mission, _, _ = run_demo("release_failed", verbose=False)
        self.assertEqual(mission.state, Mission.FAULT)
        self.assertEqual(mission.delivery_count, 0)
        self.assertIn("verification timeout: DROP", mission.error)
        self.assertEqual(mission.navigation.targets, ["demo_low", "demo_low_left"])

    def test_new_bay_resets_partial_confirmation_in_mission(self):
        mission, clock, actuator, _ = build_demo()
        mission.cargo.recognizer.inputs.samples = [(True, 500), (True, 500), (True, 150),
                                                  (True, 150), (True, 150)]
        for tick in range(80):
            mission.tick(start=tick == 0)
            if mission.state == Mission.INSPECT and mission.pickup_index == 1:
                break
            clock.advance(20)
        else:
            self.fail("second inspection never reached")
        clock.advance(20)
        mission.tick()
        self.assertEqual(mission.state, Mission.INSPECT)
        self.assertEqual(actuator.commands, [])
        clock.advance(20)
        mission.tick()
        self.assertEqual(mission.state, Mission.PICK)
        self.assertEqual(mission.polarity, NORTH)

    def test_stop_during_each_action_phase_stops_all_ports(self):
        for phase in ("PICK_MOVE", "PICK_VERIFY", "DROP_MOVE", "DROP_VERIFY"):
            mission, clock, actuator, _ = build_demo()
            for tick in range(100):
                mission.tick(start=tick == 0)
                current = mission.state + "_" + str(mission.cargo._phase)
                if current == phase:
                    break
                clock.advance(20)
            else:
                self.fail("phase not reached: " + phase)
            commands = actuator.commands[:]
            mission.tick(stop=True)
            self.assertEqual(mission.state, Mission.STOPPED)
            self.assertEqual(actuator.commands, commands)
            self.assertGreaterEqual(actuator.stops, 1)
            self.assertEqual(mission.cargo.update(), ERROR)
            self.assertEqual(mission.navigation.stop_calls, 1)

    def test_led_io_failure_cancels_manipulation_and_motion(self):
        mission, clock, actuator, outputs = build_demo()
        mission.tick(start=True)

        def fail(*args):
            raise OSError("synthetic disconnected LEDs")

        outputs.write = fail
        clock.advance(60)  # Next blink edge requires a write.
        mission.tick()
        self.assertEqual(mission.state, Mission.FAULT)
        self.assertGreaterEqual(actuator.stops, 1)
        self.assertEqual(mission.navigation.stop_calls, 1)
        self.assertTrue(any("indicators" in detail for detail in mission.cleanup_errors))


if __name__ == "__main__":
    unittest.main()
