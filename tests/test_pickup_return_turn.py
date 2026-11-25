"""Front-only pickup turn contacts and the subsequent AL main-aisle return."""

import unittest
from unittest.mock import patch

from Competition import a_lower_test as lower
from Competition import first_competition as core
from test_competition import Rig
from test_loading_area_test import AreaRig


class TurnRig(Rig):
    def __init__(self, wrapped=False):
        Rig.__init__(self, wrapped=wrapped)
        self.action = lower._PickupReturnPivot(self.now)
        self.result = None

    def feed(self, bits, ticks=1):
        for unused in range(ticks):
            self.now = (self.now + core.POLL_MS) % self.PERIOD
            self.result = self.action.step(self, self, self.now, tuple(map(int, bits)),
                                           self.messages.append)
            if self.result is not None:
                break
        return self.result


class PickupReturnTurnTests(unittest.TestCase):
    def test_four_contacts_ignore_every_side_pattern_and_resume_after_fourth(self):
        for wrapped in (False, True):
            for sides in ("00", "01", "10", "11"):
                rig = TurnRig(wrapped)
                rig.feed("11" + sides, (core.PIVOT_STOP_MS + core.PIVOT_MIN_MS)
                         // core.POLL_MS + 3)
                self.assertEqual(rig.action.contacts, 1)
                self.assertEqual(rig.command, (-core.PIVOT_DUTY, core.PIVOT_DUTY))
                for contact in (2, 3, 4):
                    rig.feed("00" + sides, core.PIVOT_DARK_MS // core.POLL_MS + 2)
                    rig.feed("11" + sides, lower.AL_PICKUP_TURN_CONFIRMATIONS)
                    self.assertEqual(rig.action.contacts, contact)
                    if contact < 4:
                        self.assertIsNone(rig.result)
                        self.assertEqual(rig.command, (-core.PIVOT_DUTY, core.PIVOT_DUTY))
                    else:
                        self.assertEqual(rig.result, "DONE")
                        self.assertEqual(rig.command, (0, 0))

    def test_flicker_single_front_and_short_dark_gaps_do_not_add_contacts(self):
        rig = TurnRig()
        rig.feed("0000", (core.PIVOT_STOP_MS + core.PIVOT_MIN_MS) // core.POLL_MS + 3)
        rig.feed("1111", lower.AL_PICKUP_TURN_CONFIRMATIONS)
        self.assertEqual(rig.action.contacts, 1)
        for unused in range(5):
            rig.feed("0001", 2)
            rig.feed("1100", 2)
            rig.feed("1010", 4)
            rig.feed("0111", 4)
        self.assertEqual(rig.action.contacts, 1)
        rig.feed("0000", core.PIVOT_DARK_MS // core.POLL_MS + 2)
        rig.feed("1100", lower.AL_PICKUP_TURN_CONFIRMATIONS - 1)
        self.assertEqual(rig.action.contacts, 1)
        rig.feed("1000")
        rig.feed("1100", lower.AL_PICKUP_TURN_CONFIRMATIONS)
        self.assertEqual(rig.action.contacts, 2)
        self.assertIsNone(rig.result)

    def test_long_third_contact_cannot_replace_fourth_contact(self):
        rig = TurnRig()
        rig.feed("1111", (core.PIVOT_STOP_MS + core.PIVOT_MIN_MS) // core.POLL_MS + 3)
        for unused in range(2):
            rig.feed("0000", core.PIVOT_DARK_MS // core.POLL_MS + 2)
            rig.feed("1111", lower.AL_PICKUP_TURN_CONFIRMATIONS)
        rig.feed("1111", core.TURN_180_LATE_MS // core.POLL_MS + 10)
        self.assertEqual(rig.action.contacts, 3)
        self.assertIsNone(rig.result)
        self.assertEqual(rig.command, (-core.PIVOT_DUTY, core.PIVOT_DUTY))
        rig.feed("1111", core.TURN_180_TIMEOUT_MS // core.POLL_MS)
        self.assertIn("timed out", rig.result)

    def test_one_contact_turn_ignores_initial_line_until_both_fronts_clear(self):
        rig = TurnRig(wrapped=True)
        rig.action = lower._PickupReturnPivot(rig.now, target_contacts=1)
        rig.feed("1111", (core.PIVOT_STOP_MS + core.PIVOT_MIN_MS) // core.POLL_MS + 5)
        self.assertEqual(rig.action.contacts, 0)
        self.assertIsNone(rig.result)
        rig.feed("0011", core.PIVOT_DARK_MS // core.POLL_MS + 2)
        rig.feed("1011", 5)
        self.assertIsNone(rig.result)
        rig.feed("1100", lower.AL_PICKUP_TURN_CONFIRMATIONS)
        self.assertEqual(rig.result, "DONE")
        self.assertEqual(rig.action.contacts, 1)

    def test_minimum_turn_guard_still_requires_live_front_pair_at_completion(self):
        with patch.object(core, "PIVOT_MIN_MS", 2000):
            rig = TurnRig()
            rig.feed("1111", core.PIVOT_STOP_MS // core.POLL_MS + 3)
            for unused in range(3):
                rig.feed("0000", core.PIVOT_DARK_MS // core.POLL_MS + 2)
                rig.feed("1111", lower.AL_PICKUP_TURN_CONFIRMATIONS)
            self.assertEqual(rig.action.contacts, 4)
            self.assertIsNone(rig.result)
            self.assertLess(rig.diff_ms(rig.now, rig.action.started),
                            core.PIVOT_STOP_MS + core.PIVOT_MIN_MS)
            rig.feed("0000", core.PIVOT_MIN_MS // core.POLL_MS)
            self.assertIsNone(rig.result)
            rig.feed("1111", lower.AL_PICKUP_TURN_CONFIRMATIONS)
            self.assertEqual(rig.result, "DONE")

    def test_return_turn_ignores_sides_then_left_turns_at_main_line(self):
        rig = AreaRig()
        rig.begin()
        for bay in range(1, 6):
            rig.visit(bay)
        rig.line_end()
        rig.feed("0000")
        rig.until(lambda: "TURN 180" in rig.controller.action.label, "0000")
        rig.feed("0011", (core.PIVOT_STOP_MS + core.PIVOT_MIN_MS) // core.POLL_MS + 3)
        for contact in range(4):
            if contact:
                rig.feed("0011", core.PIVOT_DARK_MS // core.POLL_MS + 2)
            rig.feed("1111", lower.AL_PICKUP_TURN_CONFIRMATIONS)
            if contact < 3:
                self.assertNotEqual(rig.controller.stage, "SPUR_EXIT")
        self.assertEqual(rig.controller.stage, "SPUR_EXIT")
        self.assertIsNone(rig.controller.action)
        self.assertTrue(all(value > 0 for value in rig.command))
        self.assertIsNone(rig.controller.exit_left_seen)
        self.assertIsNone(rig.controller.exit_right_seen)
        rig.feed("1111", 5)
        self.assertIsNone(rig.controller.action)
        rig.feed("1100", 5)
        rig.feed("1110")
        self.assertIsNone(rig.controller.action)
        rig.feed("1111")
        self.assertEqual(rig.controller.next_stage, "COUNT_LOADING")
        self.assertIn("LEFT", rig.controller.action.label)

    def return_spur(self):
        rig = AreaRig()
        rig.begin()
        for bay in range(1, 6):
            rig.visit(bay)
        rig.line_end()
        rig.feed("0000")
        rig.turnaround()
        self.assertEqual(rig.controller.stage, "SPUR_EXIT")
        return rig

    def test_main_aisle_requires_fresh_side_crossing_after_fourth_contact(self):
        rig = self.return_spur()
        rig.feed("1111", 100)
        self.assertIsNone(rig.controller.action)
        rig.feed("1100", 5)
        rig.feed("0000", core.PIVOT_DARK_MS // core.POLL_MS + 2)
        rig.feed("1100", 10)
        self.assertIsNone(rig.controller.action)
        rig.feed("1110")
        self.assertIsNone(rig.controller.action)
        rig.feed("1101")
        self.assertEqual(rig.controller.next_stage, "COUNT_LOADING")
        self.assertIn("LEFT", rig.controller.action.label)
        self.assertTrue(any("front contact 4/4; sides ignored" in message for message in rig.messages))

    def test_return_line_loss_stops_and_cannot_restart(self):
        rig = self.return_spur()
        rig.feed("0011", core.LINE_LOST_LIMIT_MS // core.POLL_MS + 2)
        self.assertIn("off the line", rig.controller.terminal)
        self.assertEqual(rig.command, (0, 0))
        rig.feed("1111", 100)
        self.assertEqual(rig.command, (0, 0))
        self.assertIsNone(rig.controller.action)


if __name__ == "__main__":
    unittest.main()
