"""Exercise opt-in IO ports using synthetic electrical levels and traces."""

import unittest

from drivers.ports import AnalogCargoInputs, DigitalHoldInput, IsolatedIndicatorOutputs


class FakeInput:
    def __init__(self, level):
        self.level = level
        self.reads = 0
        self.failure = None

    def value(self):
        self.reads += 1
        if self.failure:
            raise self.failure
        return self.level


class FakeADC:
    def __init__(self, counts):
        self.counts = counts
        self.reads = 0
        self.failure = None

    def read_u16(self):
        self.reads += 1
        if self.failure:
            raise self.failure
        return self.counts


class LampCircuit:
    """Track logical light state after each individual pin write."""

    def __init__(self, active_high=(True, True, True)):
        self.active_high = active_high
        self.levels = [int(not active) for active in active_high]
        self.frames = []
        self.attempts = []
        self.fail_index = None
        self.pins = tuple(LampPin(self, index) for index in range(3))

    def logical(self):
        return tuple(bool(level) == active
                     for level, active in zip(self.levels, self.active_high))


class LampPin:
    def __init__(self, circuit, index):
        self.circuit = circuit
        self.index = index

    def value(self, level):
        self.circuit.attempts.append((self.index, level))
        if self.circuit.fail_index == self.index:
            raise OSError("synthetic pin write failure")
        self.circuit.levels[self.index] = level
        self.circuit.frames.append(self.circuit.logical())


class CargoInputPortTests(unittest.TestCase):
    def test_construction_does_not_read_inputs(self):
        presence = FakeInput(1)
        held = FakeInput(1)
        adc = FakeADC(1234)
        AnalogCargoInputs(adc, presence, True)
        DigitalHoldInput(held, True)
        self.assertEqual((presence.reads, held.reads, adc.reads), (0, 0, 0))

    def test_presence_polarity_and_adc_counts_are_preserved(self):
        presence = FakeInput(1)
        adc = FakeADC(23000)
        for active_high in (True, False):
            inputs = AnalogCargoInputs(adc, presence, active_high)
            for level in (0, 1):
                presence.level = level
                self.assertEqual(inputs.sample(), (bool(level) == active_high, 23000))

    def test_missing_presence_stays_unknown_even_for_neutral_adc(self):
        inputs = AnalogCargoInputs(FakeADC(32768), None, True)
        self.assertEqual(inputs.sample(), (None, 32768))

    def test_adc_boundaries_are_valid_counts(self):
        for counts in (0, 65535):
            self.assertEqual(AnalogCargoInputs(FakeADC(counts), None, True).sample(),
                             (None, counts))

    def test_invalid_adc_values_raise_instead_of_becoming_evidence(self):
        for counts in (-1, 65536, True, False, 123.5, None, "100"):
            with self.subTest(counts=counts):
                with self.assertRaises(ValueError):
                    AnalogCargoInputs(FakeADC(counts), None, True).sample()

    def test_invalid_presence_levels_raise(self):
        for level in (-1, 2, None, "1"):
            with self.subTest(level=level):
                with self.assertRaises(ValueError):
                    AnalogCargoInputs(FakeADC(100), FakeInput(level), True).sample()

    def test_hardware_input_errors_propagate(self):
        adc = FakeADC(100)
        adc.failure = OSError("synthetic ADC failure")
        with self.assertRaises(OSError):
            AnalogCargoInputs(adc, None, True).sample()
        presence = FakeInput(1)
        presence.failure = OSError("synthetic presence failure")
        with self.assertRaises(OSError):
            AnalogCargoInputs(FakeADC(100), presence, True).sample()

    def test_held_input_missing_polarity_and_invalid_levels(self):
        self.assertIsNone(DigitalHoldInput(None, True).secured())
        held = FakeInput(0)
        for active_high in (True, False):
            inputs = DigitalHoldInput(held, active_high)
            for level in (0, 1):
                held.level = level
                self.assertIs(inputs.secured(), bool(level) == active_high)
        for level in (-1, 2, None, "0"):
            held.level = level
            with self.assertRaises(ValueError):
                DigitalHoldInput(held, True).secured()

    def test_held_input_error_is_not_reported_as_released(self):
        held = FakeInput(1)
        held.failure = OSError("synthetic held-cargo failure")
        with self.assertRaises(OSError):
            DigitalHoldInput(held, True).secured()

    def test_input_polarities_must_be_explicit_booleans(self):
        for polarity in (None, 0, 1, "high"):
            with self.assertRaises(ValueError):
                AnalogCargoInputs(FakeADC(100), None, polarity)
            with self.assertRaises(ValueError):
                DigitalHoldInput(None, polarity)


class IndicatorOutputPortTests(unittest.TestCase):
    def make_outputs(self, polarities=(True, True, True)):
        circuit = LampCircuit(polarities)
        outputs = IsolatedIndicatorOutputs(*circuit.pins, active_high=polarities)
        return outputs, circuit

    def test_construction_never_writes_pins(self):
        _, circuit = self.make_outputs()
        self.assertEqual(circuit.attempts, [])

    def test_color_change_breaks_before_make_without_dual_color_pulse(self):
        outputs, circuit = self.make_outputs()
        outputs.write(True, False, True)
        self.assertEqual(circuit.logical(), (True, False, True))
        transition_start = len(circuit.frames)
        outputs.write(False, True, True)
        frames = circuit.frames[transition_start:]
        self.assertEqual(circuit.logical(), (False, True, True))
        self.assertTrue(any(not red and not green for red, green, _ in frames))
        self.assertTrue(all(not (red and green) for red, green, _ in circuit.frames))

    def test_active_low_and_mixed_polarities_have_same_logical_behavior(self):
        for polarities in ((False, False, False), (False, True, False)):
            with self.subTest(polarities=polarities):
                outputs, circuit = self.make_outputs(polarities)
                outputs.write(True, False, True)
                self.assertEqual(circuit.logical(), (True, False, True))
                outputs.write(False, True, False)
                self.assertEqual(circuit.logical(), (False, True, False))
                outputs.write(False, False, True)
                self.assertEqual(circuit.logical(), (False, False, True))
                self.assertTrue(all(not (red and green)
                                    for red, green, _ in circuit.frames))

    def test_invalid_or_dual_color_commands_are_rejected_before_any_write(self):
        outputs, circuit = self.make_outputs()
        for command in ((True, True, False), (1, False, False),
                        (False, None, False), (False, False, 0)):
            with self.subTest(command=command):
                with self.assertRaises(ValueError):
                    outputs.write(*command)
        self.assertEqual(circuit.attempts, [])

    def test_failed_color_switch_never_enables_opposite_light(self):
        # Failed turn-off of the old color must abort before the new color-on.
        for polarities in ((True, True, True), (False, False, False)):
            for old_color in (0, 1):
                with self.subTest(polarities=polarities, old_color=old_color):
                    outputs, circuit = self.make_outputs(polarities)
                    outputs.write(old_color == 0, old_color == 1, False)
                    circuit.attempts.clear()
                    circuit.fail_index = old_color
                    with self.assertRaises(OSError):
                        outputs.write(old_color != 0, old_color != 1, False)
                    opposite = 1 - old_color
                    opposite_on = int(polarities[opposite])
                    self.assertNotIn((opposite, opposite_on), circuit.attempts)
                    self.assertTrue(all(not (red and green)
                                        for red, green, _ in circuit.frames))

    def test_output_polarities_require_three_explicit_booleans(self):
        circuit = LampCircuit()
        for polarities in ((), (True, False), (True, False, True, False),
                           (1, True, True), (None, True, False)):
            with self.assertRaises(ValueError):
                IsolatedIndicatorOutputs(*circuit.pins, active_high=polarities)
        self.assertEqual(circuit.attempts, [])


if __name__ == "__main__":
    unittest.main()
