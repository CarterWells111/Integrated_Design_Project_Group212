"""Synthetic indicator checks; no GPIO or physical LEDs are exercised."""

import unittest

from indicators import AmberPolicy, BLINK, OFF, ON, StateIndicators
from interfaces import NORTH, SOUTH
from tools.simulate import ManualClock


class RecordingOutputs:
    def __init__(self):
        self.frames = []
        self.fail = False

    def write(self, red, green, amber):
        if self.fail:
            raise OSError("synthetic LED write failure")
        self.frames.append((red, green, amber))


class WrappingClock(ManualClock):
    def now_ms(self):
        return self.value % 1024

    def diff_ms(self, newer, older):
        return ((newer - older + 512) % 1024) - 512


def make_indicators(policy=None, clock=None, half_period=100):
    outputs = RecordingOutputs()
    timer = clock if clock is not None else ManualClock()
    modes = policy if policy is not None else AmberPolicy(OFF, BLINK, ON)
    indicators = StateIndicators(outputs, timer, modes, half_period)
    return indicators, outputs, timer


class IndicatorsTests(unittest.TestCase):
    def test_construction_has_no_output_or_clock_side_effect(self):
        class UntouchedClock:
            def now_ms(self):
                raise AssertionError("constructor read the clock")

        lamps, outputs, _ = make_indicators(clock=UntouchedClock())
        self.assertEqual(outputs.frames, [])
        self.assertEqual(lamps.state, "WAIT_FOR_START")

    def test_waiting_applies_explicit_policy_on_first_update(self):
        lamps, outputs, _ = make_indicators(AmberPolicy(ON, OFF, OFF))
        lamps.update()
        self.assertEqual(outputs.frames, [(False, False, True)])

    def test_north_south_are_steady_and_mutually_exclusive(self):
        lamps, outputs, timer = make_indicators()
        lamps.set_state("PICK", NORTH)
        timer.advance(100)
        lamps.update()
        lamps.set_state("GO_TO_DEPOT", SOUTH)
        timer.advance(100)
        lamps.update()
        self.assertEqual(outputs.frames,
                         [(True, False, True), (True, False, False),
                          (False, True, False), (False, True, True)])
        self.assertTrue(all(not (red and green) for red, green, _ in outputs.frames))

    def test_none_clears_polarity_on_next_route(self):
        lamps, outputs, _ = make_indicators()
        lamps.set_state("DROP", NORTH)
        lamps.set_state("GO_TO_PICKUP", None)
        self.assertEqual(outputs.frames[-1], (False, False, True))

    def test_unchanged_outputs_are_not_written_repeatedly(self):
        lamps, outputs, _ = make_indicators(AmberPolicy(OFF, ON, OFF))
        lamps.set_state("PICK", NORTH)
        lamps.update()
        lamps.set_state("GO_TO_DEPOT", NORTH)
        self.assertEqual(outputs.frames, [(True, False, True)])

    def test_irregular_updates_preserve_blink_phase_and_skip_missed_edges(self):
        lamps, outputs, timer = make_indicators()
        lamps.set_state("INSPECT", None)
        timer.advance(350)
        lamps.update()
        self.assertEqual(outputs.frames[-1], (False, False, False))
        timer.advance(50)
        lamps.update()
        self.assertEqual(outputs.frames[-1], (False, False, True))
        self.assertEqual(len(outputs.frames), 3)

    def test_wraparound_is_handled_with_clock_differences(self):
        lamps, outputs, timer = make_indicators(clock=WrappingClock(1000))
        lamps.set_state("PICK", NORTH)
        timer.advance(110)
        lamps.update()
        self.assertEqual(outputs.frames[-1], (True, False, False))
        timer.advance(90)
        lamps.update()
        self.assertEqual(outputs.frames[-1], (True, False, True))

    def test_stop_during_blink_latches_and_preserves_known_polarity(self):
        lamps, outputs, timer = make_indicators(AmberPolicy(OFF, BLINK, OFF))
        lamps.set_state("PICK", NORTH)
        lamps.stop()
        self.assertEqual(outputs.frames[-1], (True, False, False))
        self.assertTrue(lamps.stopped)
        timer.advance(1000)
        lamps.update()
        lamps.stop()
        self.assertEqual(outputs.frames, [(True, False, True), (True, False, False)])
        with self.assertRaises(RuntimeError):
            lamps.set_state("GO_TO_PICKUP", None)

    def test_terminal_mode_uses_stopped_policy_and_cannot_restart(self):
        lamps, outputs, _ = make_indicators(AmberPolicy(OFF, BLINK, ON))
        lamps.set_state("FAULT", SOUTH)
        self.assertEqual(outputs.frames[-1], (False, True, True))
        with self.assertRaises(RuntimeError):
            lamps.set_state("WAIT_FOR_START", None)

    def test_failed_write_is_retried_by_shutdown_and_stop_remains_latched(self):
        lamps, outputs, _ = make_indicators(AmberPolicy(OFF, ON, OFF))
        lamps.update()
        outputs.fail = True
        with self.assertRaises(OSError):
            lamps.set_state("PICK", NORTH)
        with self.assertRaises(OSError):
            lamps.stop()
        self.assertTrue(lamps.stopped)
        outputs.fail = False
        lamps.stop()
        self.assertEqual(outputs.frames[-1], (True, False, False))

    def test_failed_partial_write_invalidates_previous_output_cache(self):
        lamps, outputs, _ = make_indicators(AmberPolicy(OFF, ON, OFF))
        lamps.update()
        original_write = outputs.write

        def partial_failure(red, green, amber):
            outputs.frames.append((red, green, amber))
            raise OSError("partial failure")

        outputs.write = partial_failure
        with self.assertRaises(OSError):
            lamps.set_state("GO_TO_PICKUP", None)
        outputs.write = original_write
        lamps.stop()
        self.assertEqual(outputs.frames,
                         [(False, False, False), (False, False, True),
                          (False, False, False)])

    def test_invalid_state_or_polarity_does_not_mutate_or_write(self):
        lamps, outputs, _ = make_indicators()
        for state, polarity in (("invalid", NORTH), ("PICK", "unknown")):
            with self.assertRaises(ValueError):
                lamps.set_state(state, polarity)
        self.assertEqual(outputs.frames, [])
        self.assertEqual(lamps.state, "WAIT_FOR_START")
        self.assertIsNone(lamps.polarity)

    def test_policy_is_required_and_all_modes_are_validated(self):
        for modes in (("invalid", ON, OFF), (OFF, "invalid", OFF),
                      (OFF, ON, BLINK), (OFF, ON, None)):
            with self.assertRaises(ValueError):
                AmberPolicy(*modes)
        with self.assertRaises(ValueError):
            StateIndicators(RecordingOutputs(), ManualClock(), None, 100)

    def test_half_period_must_be_positive_integer(self):
        for value in (0, -1, 0.5, True, None):
            with self.assertRaises(ValueError):
                make_indicators(half_period=value)

    def test_policy_is_copied_at_construction(self):
        policy = AmberPolicy(OFF, ON, OFF)
        lamps, outputs, _ = make_indicators(policy)
        policy.waiting = ON
        lamps.update()
        self.assertEqual(outputs.frames, [(False, False, False)])

    def test_policy_edits_before_construction_are_revalidated(self):
        policy = AmberPolicy(OFF, ON, OFF)
        policy.active = "invalid"
        with self.assertRaises(ValueError):
            make_indicators(policy)


if __name__ == "__main__":
    unittest.main()
