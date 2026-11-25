"""Adjacent-spur connector replay; sensor signatures are synthetic, not angles."""

import unittest
from unittest.mock import patch

from Competition import first_competition as core
from Competition import a_upper_test, b_lower_test, b_upper_test
from test_competition import Rig
from test_competition_routes import RouteRig


class LinkRig(Rig):
    def __init__(self, side="RIGHT", wrapped=False):
        Rig.__init__(self, wrapped=wrapped)
        self.link = core._BayLink(side, self.now)
        self.result = None

    def feed(self, bits, ticks=1):
        for unused in range(ticks):
            self.now = (self.now + core.POLL_MS) % self.PERIOD
            if self.result is not None:
                break
            self.result = self.link.step(self, self, self.now, tuple(map(int, bits)), self.messages.append)
            if self.result is not None:
                self.stop()  # The controller consumes DONE/errors in the same tick.
        return self.result

    def first_turn(self):
        self.feed("1100", (core.PIVOT_STOP_MS + core.BAY_LINK_REVERSE_MS) // core.POLL_MS)
        self.feed("1100", core.BAY_LINK_CONFIRMATIONS)
        if self.link.phase != "FIRST_PIVOT":
            raise AssertionError("Reverse/front confirmation did not start the first turn")

    def advance(self):
        self.first_turn()
        self.feed("0011", (core.PIVOT_STOP_MS + core.PIVOT_MIN_MS + core.PIVOT_DARK_MS)
                  // core.POLL_MS + 5)
        self.feed("1111", core.TURN_FRONT_PAIR_CONFIRMATIONS)
        if self.link.phase != "ADVANCE":
            raise AssertionError("Side interference prevented first-turn completion")

    def second_turn(self):
        self.advance()
        self.feed("1100", core.BAY_LINK_FORWARD_MIN_MS // core.POLL_MS)
        self.feed("0000", core.BAY_LINK_CONFIRMATIONS)
        if self.link.phase != "SECOND_PIVOT":
            raise AssertionError("Stable all-dark did not start the second turn")

    def align_next(self):
        self.feed("0011", (core.PIVOT_STOP_MS + core.PIVOT_MIN_MS + core.PIVOT_DARK_MS)
                  // core.POLL_MS + 5)
        return self.feed("1100", core.TURN_FRONT_PAIR_CONFIRMATIONS)


class BayLinkTests(unittest.TestCase):
    def test_reverse_motor_output_lasts_two_seconds_after_original_pause(self):
        rig = LinkRig()
        rig.feed("1100", core.PIVOT_STOP_MS // core.POLL_MS - 1)
        self.assertEqual(rig.command, (0, 0))
        rig.feed("1100")
        first_reverse = rig.now
        self.assertEqual(rig.command, (-core.BAY_LINK_REVERSE_DUTY,) * 2)
        rig.feed("1100", core.BAY_LINK_REVERSE_MS // core.POLL_MS - 1)
        self.assertEqual(rig.command, (-core.BAY_LINK_REVERSE_DUTY,) * 2)
        rig.feed("1100")
        self.assertEqual(rig.diff_ms(rig.now, first_reverse), 2000)
        self.assertEqual(rig.command, (0, 0))
        self.assertEqual(rig.link.phase, "REVERSE_CONFIRM")

    def test_first_turn_ignores_sides_and_second_turn_uses_opposite_direction(self):
        for first, command in (("RIGHT", (0.55, -0.55)), ("LEFT", (-0.55, 0.55))):
            rig = LinkRig(first)
            rig.first_turn()
            rig.feed("0011", (core.PIVOT_STOP_MS + core.PIVOT_MIN_MS + core.PIVOT_DARK_MS)
                      // core.POLL_MS + 5)
            self.assertEqual(rig.command, command)
            rig.feed("1111", core.TURN_FRONT_PAIR_CONFIRMATIONS)
            self.assertEqual(rig.link.phase, "ADVANCE")
            rig.feed("1100", core.BAY_LINK_FORWARD_MIN_MS // core.POLL_MS)
            rig.feed("0000", core.BAY_LINK_CONFIRMATIONS)
            rig.feed("0011", (core.PIVOT_STOP_MS + core.PIVOT_MIN_MS + core.PIVOT_DARK_MS)
                      // core.POLL_MS + 5)
            self.assertEqual(rig.command, command[::-1])
            rig.feed("1100", core.TURN_FRONT_PAIR_CONFIRMATIONS)
            self.assertEqual(rig.result, "DONE")

    def test_first_turn_must_leave_its_starting_line(self):
        rig = LinkRig()
        rig.first_turn()
        rig.feed("1111", (core.PIVOT_STOP_MS + core.PIVOT_MIN_MS) // core.POLL_MS + 20)
        self.assertEqual(rig.link.phase, "FIRST_PIVOT")
        self.assertIsNone(rig.result)

    def test_single_front_and_flashes_do_not_finish_first_turn(self):
        rig = LinkRig()
        rig.first_turn()
        rig.feed("0011", 60)
        start = len(rig.commands)
        rig.feed("1011", 2)
        self.assertEqual(rig.link.phase, "FIRST_PIVOT")
        rig.feed("1111")
        self.assertEqual(rig.link.phase, "FIRST_PIVOT")
        rig.feed("1011")
        rig.feed("1111")
        self.assertEqual(rig.link.phase, "FIRST_PIVOT")
        self.assertEqual({command[1:] for command in rig.commands[start:]}, {(0.55, -0.55)})
        rig.feed("1111")
        self.assertEqual(rig.link.phase, "ADVANCE")

    def test_advance_runs_at_least_half_second_even_if_all_sensors_are_dark(self):
        rig = LinkRig()
        rig.advance()
        rig.feed("0000", core.BAY_LINK_FORWARD_MIN_MS // core.POLL_MS - 1)
        self.assertEqual(rig.link.phase, "ADVANCE")
        self.assertEqual(rig.command, (core.FOLLOW_DUTY, core.RIGHT_FOLLOW_DUTY))
        rig.feed("0000", core.BAY_LINK_CONFIRMATIONS)
        self.assertEqual(rig.link.phase, "SECOND_PIVOT")

    def test_advance_requires_all_four_dark_not_just_the_front_pair(self):
        rig = LinkRig()
        rig.advance()
        rig.feed("0011", core.BAY_LINK_FORWARD_MIN_MS // core.POLL_MS + 20)
        self.assertEqual(rig.link.phase, "ADVANCE")
        rig.feed("0000", core.BAY_LINK_CONFIRMATIONS - 1)
        rig.feed("0001")
        rig.feed("0000", core.BAY_LINK_CONFIRMATIONS - 1)
        self.assertEqual(rig.link.phase, "ADVANCE")
        rig.feed("0000")
        self.assertEqual(rig.link.phase, "SECOND_PIVOT")

    def test_second_turn_requires_live_1100_and_has_no_extra_pivot_time(self):
        rig = LinkRig()
        rig.second_turn()
        rig.feed("0011", 60)
        rig.feed("1111", 10)
        self.assertIsNone(rig.result)
        rig.feed("1101", 10)
        self.assertIsNone(rig.result)
        rig.feed("1100")
        self.assertIsNone(rig.result)
        self.assertEqual(rig.command, (-0.55, 0.55))
        rig.feed("1100")
        self.assertEqual(rig.result, "DONE")

    def test_missing_front_line_after_reverse_stops_before_turning(self):
        rig = LinkRig()
        rig.feed("0000", (core.PIVOT_STOP_MS + core.BAY_LINK_REVERSE_MS
                           + core.BAY_LINK_REVERSE_CONFIRM_TIMEOUT_MS) // core.POLL_MS + 2)
        self.assertIn("reverse ended without", rig.result)
        self.assertEqual(rig.command, (0, 0))

    def test_each_pivot_times_out_without_a_valid_target(self):
        rig = LinkRig()
        rig.first_turn()
        rig.feed("0011", (core.PIVOT_STOP_MS + core.PIVOT_TIMEOUT_MS) // core.POLL_MS + 2)
        self.assertIn("timed out", rig.result)
        self.assertEqual(rig.command, (0, 0))
        rig = LinkRig()
        rig.second_turn()
        rig.feed("0011", 60)
        rig.feed("1111", core.PIVOT_TIMEOUT_MS // core.POLL_MS)
        self.assertIn("timed out", rig.result)
        self.assertEqual(rig.command, (0, 0))

    def test_advance_timeout_cannot_fabricate_the_next_spur(self):
        rig = LinkRig()
        rig.advance()
        rig.feed("1100", core.BAY_LINK_FORWARD_TIMEOUT_MS // core.POLL_MS + 1)
        self.assertIn("advance timed out", rig.result)
        self.assertEqual(rig.command, (0, 0))

    def test_direct_connector_supports_tick_wraparound(self):
        rig = LinkRig(wrapped=True)
        rig.second_turn()
        self.assertEqual(rig.align_next(), "DONE")

    def test_bad_configuration_is_rejected_before_any_output(self):
        for key, value in (("BAY_LINK_REVERSE_MS", 0), ("BAY_LINK_FORWARD_MIN_MS", -1),
                           ("BAY_LINK_FORWARD_TIMEOUT_MS", core.BAY_LINK_FORWARD_MIN_MS),
                           ("BAY_LINK_REVERSE_CONFIRM_TIMEOUT_MS", 1 << 29),
                           ("BAY_LINK_CONFIRMATIONS", 0), ("BAY_LINK_REVERSE_DUTY", 2)):
            with patch.object(core, key, value):
                with self.assertRaises(ValueError):
                    core._BayLink("RIGHT", 0)

    def bay_end(self, entry=None):
        rig = Rig() if entry is None else RouteRig(entry)
        rig.begin()
        if entry is None:
            for unused in range(3):
                rig.branch("RIGHT")
        else:
            for unused in range(1 if rig.controller.upper else 3):
                rig.row(rig.controller.spur_side)
        rig.pivot_to("SPUR_IN")
        rig.line_end()
        return rig

    def phase(self, rig, target):
        if target == "REVERSE":
            return
        if rig.controller.action.require_reverse_pair:
            rig.until(lambda: rig.controller.action.phase == "REVERSE_CONFIRM")
            if target == "REVERSE_CONFIRM":
                return
        rig.until(lambda: rig.controller.action.phase == "FIRST_PIVOT")
        if target == "FIRST_PIVOT":
            return
        rig.feed("0011", 60)
        rig.feed("1111", core.TURN_FRONT_PAIR_CONFIRMATIONS)
        if target == "ADVANCE":
            return
        rig.feed("1100", rig.controller.action.forward_ms // core.POLL_MS)
        if rig.controller.action.require_dark_advance:
            rig.feed("0000", core.BAY_LINK_CONFIRMATIONS)

    def test_stop_at_every_phase_keeps_bay_index_and_latches_all_routes(self):
        for entry in (None, a_upper_test, b_lower_test, b_upper_test):
            for phase in ("REVERSE", "FIRST_PIVOT", "ADVANCE", "SECOND_PIVOT"):
                with self.subTest(entry=entry, phase=phase):
                    rig = self.bay_end(entry)
                    self.phase(rig, phase)
                    self.assertEqual(rig.controller.action.phase, phase)
                    self.assertEqual(rig.controller.bay, 1)
                    self.assertEqual(rig.controller.next_bay, 2)
                    rig.controller.stop("Operator stop")
                    rig.feed("1111", 50)
                    rig.feed("1100", 50)
                    self.assertEqual(rig.command, (0, 0))
                    self.assertEqual(rig.controller.bay, 1)
                    self.assertIsNone(rig.controller.next_bay)
                    self.assertEqual(rig.servo, [])

    def test_front_pair_end_detection_ignores_side_lights_and_steering_resumes(self):
        rig = Rig()
        rig.begin()
        for unused in range(3):
            rig.branch("RIGHT")
        rig.pivot_to("SPUR_IN")
        rig.follow_spur()
        rig.feed("0011", core.MARKER_CONFIRMATIONS)
        self.assertIsInstance(rig.controller.action, core._BayLink)
        rig.next_bay()
        self.assertEqual(rig.controller.bay, 2)
        rig.feed("1000", 3)
        self.assertLess(rig.command[0], rig.command[1])
        rig.feed("0100", 6)
        self.assertGreater(rig.command[0], rig.command[1])

    def test_first_connector_uses_configured_directions_for_each_rack_and_level(self):
        for entry, side in ((None, "LEFT"), (a_upper_test, "RIGHT"),
                            (b_lower_test, "RIGHT"), (b_upper_test, "LEFT")):
            rig = self.bay_end(entry)
            self.assertEqual(rig.controller.action.first_side, side)
            self.assertEqual(rig.controller.action.second_side, "RIGHT" if side == "LEFT" else "LEFT")

    def test_sixth_bay_keeps_one_original_turnaround_and_normal_home_return(self):
        rig = Rig()
        rig.begin()
        for bay in range(1, 7):
            rig.visit(bay, take=bay == 6)
        self.assertEqual(sum(message.startswith("Direct bay link:") for message in rig.messages), 5)
        self.assertEqual(sum("Loading bay: backed up, turning 180 degrees" in message
                             for message in rig.messages), 1)
        self.assertEqual([event[1] for event in rig.servo], ["CLOSE", "UP"])
        self.assertIn("route test complete", rig.loading_and_home())


if __name__ == "__main__":
    unittest.main()
