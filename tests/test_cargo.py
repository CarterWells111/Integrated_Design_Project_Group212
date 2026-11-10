"""Cargo behavior with synthetic samples and feedback, never real hardware."""

import unittest

from cargo import ActionStep, CargoController, CargoRecognizer, PackageVerifier, PolarityBands
from interfaces import DONE, DROP, EMPTY, ERROR, NORTH, PICK, RUNNING, SOUTH, UNKNOWN
from tools.simulate import ManualClock


class Samples:
    def __init__(self, values):
        self.values = list(values)

    def sample(self):
        return self.values.pop(0) if self.values else (None, None)


class HeldSamples:
    def __init__(self, values):
        self.values = list(values)

    def secured(self):
        return self.values.pop(0) if self.values else None


class Actuator:
    def __init__(self):
        self.commands = []
        self.polls = []
        self.status = DONE
        self.stops = 0
        self.fail_stop = False

    def command(self, target):
        self.commands.append(target)

    def poll(self, target):
        self.polls.append(target)
        return self.status

    def stop(self):
        self.stops += 1
        if self.fail_stop:
            raise OSError("synthetic hold failure")


class WrappingClock(ManualClock):
    def now_ms(self):
        return self.value % 1024

    def diff_ms(self, newer, older):
        return ((newer - older + 512) % 1024) - 512


def bands():
    # Deliberately N below S; the implementation must not assume sensor sign.
    return PolarityBands(100, 200, 800, 900)


def make_controller(samples=None, held=None, clock=None):
    inputs = Samples([(True, 150), (True, 150)] if samples is None else samples)
    recognizer = CargoRecognizer(inputs, bands(), confirmations=2)
    actuator = Actuator()
    verifier = PackageVerifier(HeldSamples([True, True, True, False, False] if held is None else held))
    timer = clock if clock is not None else ManualClock()
    controller = CargoController(
        recognizer, actuator, verifier, timer,
        [ActionStep("close", 100), ActionStep("carry", 100)],
        [ActionStep("place", 100), ActionStep("open", 100)],
        verify_timeout_ms=100, inspection_max_age_ms=50, initially_holding=False,
    )
    return controller, actuator, timer


def confirm_north(controller):
    controller.begin_inspection()
    assert controller.inspect() == UNKNOWN
    assert controller.inspect() == NORTH


class RecognitionTests(unittest.TestCase):
    def test_calibration_is_labelled_not_assumed_sign(self):
        calibrated = PolarityBands.from_samples([850, 860], [150, 160], margin=5)
        self.assertEqual(calibrated.classify(True, 850), NORTH)
        self.assertEqual(calibrated.classify(True, 160), SOUTH)

    def test_rejects_invalid_and_overlapping_calibration(self):
        for args in [(1, 2, 2, 3), (3, 1, 8, 9), (0, float("nan"), 8, 9),
                     (0, 2, 8, float("inf")), (False, 2, 8, 9)]:
            with self.subTest(args=args), self.assertRaises(ValueError):
                PolarityBands(*args)
        for north, south, margin in [([], [1], 0), ([1], [2], 1), ([1], [5], -1),
                                      ([1], [float("nan")], 0)]:
            with self.subTest(north=north, south=south), self.assertRaises(ValueError):
                PolarityBands.from_samples(north, south, margin)

    def test_neutral_weak_or_missing_field_is_not_empty(self):
        for present in (True, None):
            for field in (0, 500, None, float("nan"), float("inf"), False):
                self.assertEqual(bands().classify(present, field), UNKNOWN)
        self.assertEqual(bands().classify(False, None), EMPTY)

    def test_requires_consecutive_samples_and_resets_on_noise(self):
        recognizer = CargoRecognizer(Samples([(True, 150), (True, 500),
                                              (True, 150), (True, 850), (True, 850)]), bands())
        self.assertEqual([recognizer.inspect() for _ in range(5)],
                         [UNKNOWN, UNKNOWN, UNKNOWN, UNKNOWN, SOUTH])

    def test_empty_is_confirmed_and_each_result_consumes_its_window(self):
        recognizer = CargoRecognizer(Samples([(False, None)] * 4), bands())
        self.assertEqual([recognizer.inspect() for _ in range(4)],
                         [UNKNOWN, EMPTY, UNKNOWN, EMPTY])

    def test_invalid_presence_protocol_raises(self):
        recognizer = CargoRecognizer(Samples([(1, 150)]), bands())
        with self.assertRaises(ValueError):
            recognizer.inspect()


class VerificationTests(unittest.TestCase):
    def test_pick_and_drop_require_new_matching_evidence(self):
        verifier = PackageVerifier(HeldSamples([True, None, True, True, False, False]))
        verifier.begin(PICK)
        self.assertEqual([verifier.verify(PICK) for _ in range(4)],
                         [RUNNING, RUNNING, RUNNING, DONE])
        verifier.begin(DROP)
        self.assertEqual(verifier.verify(DROP), RUNNING)
        self.assertEqual(verifier.verify(DROP), DONE)

    def test_no_feedback_never_succeeds(self):
        verifier = PackageVerifier(HeldSamples([None] * 5))
        verifier.begin(PICK)
        self.assertTrue(all(verifier.verify(PICK) == RUNNING for _ in range(5)))

    def test_wrong_action_and_invalid_feedback_rejected(self):
        verifier = PackageVerifier(HeldSamples([1]))
        with self.assertRaises(RuntimeError):
            verifier.verify(PICK)
        verifier.begin(PICK)
        with self.assertRaises(RuntimeError):
            verifier.verify(DROP)
        with self.assertRaises(ValueError):
            verifier.verify(PICK)


class ControllerTests(unittest.TestCase):
    def test_constructor_has_no_port_side_effect(self):
        controller, actuator, timer = make_controller()
        self.assertEqual(actuator.commands, [])
        self.assertEqual(actuator.stops, 0)
        self.assertEqual(controller.update(), ERROR)
        self.assertEqual(timer.value, 0)

    def test_pick_drop_require_all_steps_and_package_feedback(self):
        controller, actuator, _ = make_controller()
        confirm_north(controller)
        controller.start(PICK)
        self.assertIsNone(controller.holding)
        self.assertEqual(actuator.commands, ["close"])
        self.assertEqual([controller.update() for _ in range(4)],
                         [RUNNING, RUNNING, RUNNING, DONE])
        self.assertTrue(controller.holding)
        self.assertEqual(controller.update(), DONE)
        controller.start(DROP)
        self.assertEqual([controller.update() for _ in range(4)],
                         [RUNNING, RUNNING, RUNNING, DONE])
        self.assertFalse(controller.holding)
        self.assertEqual(actuator.commands, ["close", "carry", "place", "open"])

    def test_drop_rechecks_fresh_payload_evidence_before_any_command(self):
        cases = ((False, RuntimeError, "lost before unloading", False),
                 (None, RuntimeError, "unavailable before unloading", None),
                 (1, ValueError, "secured observation", None))
        for feedback, error, reason, holding in cases:
            with self.subTest(feedback=feedback):
                controller, actuator, _ = make_controller(held=[True, True, feedback])
                confirm_north(controller)
                controller.start(PICK)
                self.assertEqual([controller.update() for _ in range(4)],
                                 [RUNNING, RUNNING, RUNNING, DONE])
                self.assertIs(controller.holding, True)
                with self.assertRaisesRegex(error, reason):
                    controller.start(DROP)
                self.assertEqual(actuator.commands, ["close", "carry"])
                self.assertIs(controller.holding, holding)

    def test_unknown_empty_stale_and_missing_inspections_cannot_pick(self):
        for samples in ([], [(False, None)] * 2, [(True, 500)] * 2):
            controller, actuator, _ = make_controller(samples=samples)
            controller.inspect()
            controller.inspect()
            with self.assertRaises(RuntimeError):
                controller.start(PICK)
            self.assertEqual(actuator.commands, [])
        controller, actuator, clock = make_controller()
        confirm_north(controller)
        clock.advance(51)
        with self.assertRaises(RuntimeError):
            controller.start(PICK)
        self.assertEqual(actuator.commands, [])

    def test_new_station_discards_partial_confirmation_and_pick_permission(self):
        controller, _, _ = make_controller(samples=[(True, 150)] * 5)
        self.assertEqual(controller.inspect(), UNKNOWN)
        controller.begin_inspection()
        self.assertEqual(controller.inspect(), UNKNOWN)
        self.assertEqual(controller.inspect(), NORTH)
        controller.begin_inspection()
        with self.assertRaises(RuntimeError):
            controller.start(PICK)

    def test_drop_requires_verified_held_load_and_active_action_cannot_overlap(self):
        controller, actuator, _ = make_controller()
        with self.assertRaises(RuntimeError):
            controller.start(DROP)
        confirm_north(controller)
        controller.start(PICK)
        with self.assertRaises(RuntimeError):
            controller.start(PICK)
        with self.assertRaises(RuntimeError):
            controller.inspect()
        self.assertEqual(actuator.commands, ["close"])

    def test_elapsed_time_only_faults_and_never_finishes_motion(self):
        controller, actuator, clock = make_controller()
        confirm_north(controller)
        actuator.status = RUNNING
        controller.start(PICK)
        clock.advance(100)
        self.assertEqual(controller.update(), ERROR)
        self.assertIn("timeout: close", controller.error)
        self.assertEqual(actuator.commands, ["close"])
        self.assertEqual(actuator.stops, 1)
        self.assertIsNone(controller.holding)
        with self.assertRaises(RuntimeError):
            controller.start(PICK)

    def test_no_payload_feedback_times_out_after_movement(self):
        controller, actuator, clock = make_controller(held=[])
        confirm_north(controller)
        controller.start(PICK)
        controller.update()
        controller.update()
        self.assertEqual(controller.update(), RUNNING)
        clock.advance(100)
        self.assertEqual(controller.update(), ERROR)
        self.assertIn("verification timeout", controller.error)
        self.assertEqual(actuator.stops, 1)
        self.assertIsNone(controller.holding)

    def test_motion_invalid_status_and_port_exception_fault_and_hold(self):
        for status in (ERROR, "bad"):
            controller, actuator, _ = make_controller()
            confirm_north(controller)
            actuator.status = status
            controller.start(PICK)
            self.assertEqual(controller.update(), ERROR)
            self.assertEqual(actuator.stops, 1)
        controller, actuator, _ = make_controller()
        confirm_north(controller)
        controller.start(PICK)

        def broken_poll(target):
            raise OSError("synthetic feedback IO failure")

        actuator.poll = broken_poll
        self.assertEqual(controller.update(), ERROR)
        self.assertIn("feedback IO failure", controller.error)
        self.assertEqual(actuator.stops, 1)

    def test_command_failure_is_latched_and_requests_hold(self):
        controller, actuator, _ = make_controller()
        confirm_north(controller)

        def broken_command(target):
            raise OSError("synthetic command failure")

        actuator.command = broken_command
        with self.assertRaises(OSError):
            controller.start(PICK)
        self.assertEqual(controller.update(), ERROR)
        self.assertEqual(actuator.stops, 1)

    def test_stop_at_each_step_and_verification_never_opens_or_restarts(self):
        for completed_updates in range(4):
            controller, actuator, _ = make_controller()
            confirm_north(controller)
            controller.start(PICK)
            for _ in range(completed_updates):
                controller.update()
            commands = actuator.commands[:]
            controller.stop()
            self.assertEqual(controller.update(), ERROR)
            self.assertEqual(actuator.commands, commands)
            self.assertNotIn("open", commands)
            self.assertIsNone(controller.holding)
            with self.assertRaises(RuntimeError):
                controller.start(PICK)
            controller.stop()
            self.assertEqual(actuator.stops, 2)

    def test_failed_hold_is_recorded_and_explicit_stop_can_retry(self):
        controller, actuator, clock = make_controller()
        confirm_north(controller)
        controller.start(PICK)
        actuator.fail_stop = True
        clock.advance(100)
        self.assertEqual(controller.update(), ERROR)
        self.assertIn("hold failure", controller.cleanup_error)
        with self.assertRaises(OSError):
            controller.stop()
        actuator.fail_stop = False
        controller.stop()
        self.assertEqual(actuator.stops, 3)

    def test_inspection_and_motion_deadlines_support_tick_wrap(self):
        controller, actuator, clock = make_controller(clock=WrappingClock(1000))
        confirm_north(controller)
        clock.advance(30)
        controller.start(PICK)
        actuator.status = RUNNING
        clock.advance(99)
        self.assertEqual(controller.update(), RUNNING)
        clock.advance(1)
        self.assertEqual(controller.update(), ERROR)

    def test_stop_attempts_actuator_without_auxiliary_sensor_cleanup(self):
        controller, actuator, _ = make_controller()
        confirm_north(controller)
        controller.start(PICK)

        def broken_reset():
            raise OSError("synthetic sensor reset failure")

        controller.recognizer.reset = broken_reset
        controller.stop()
        self.assertEqual(actuator.stops, 1)
        self.assertEqual(controller.update(), ERROR)

    def test_verifier_exception_latches_error_and_holds_cargo(self):
        controller, actuator, _ = make_controller()
        confirm_north(controller)
        controller.start(PICK)
        controller.update()
        controller.update()

        def broken_verify(action):
            raise OSError("synthetic load-sensor failure")

        controller.verifier.verify = broken_verify
        self.assertEqual(controller.update(), ERROR)
        self.assertIn("load-sensor failure", controller.error)
        self.assertEqual(actuator.stops, 1)
        self.assertIsNone(controller.holding)

    def test_inspection_io_failure_does_not_leave_pick_permission(self):
        controller, actuator, _ = make_controller()
        confirm_north(controller)

        def broken_sample():
            raise OSError("synthetic Hall input failure")

        controller.recognizer.inputs.sample = broken_sample
        with self.assertRaises(OSError):
            controller.inspect()
        with self.assertRaises(RuntimeError):
            controller.start(PICK)
        self.assertEqual(actuator.commands, [])
        self.assertEqual(actuator.stops, 1)

    def test_bad_configuration_rejected_without_commands(self):
        for target, timeout in [("", 10), ("close", 0), ("close", True)]:
            with self.assertRaises(ValueError):
                ActionStep(target, timeout)
        for confirmations in (0, -1, True, 1.5):
            with self.assertRaises(ValueError):
                CargoRecognizer(Samples([]), bands(), confirmations)
            with self.assertRaises(ValueError):
                PackageVerifier(HeldSamples([]), confirmations)


if __name__ == "__main__":
    unittest.main()
