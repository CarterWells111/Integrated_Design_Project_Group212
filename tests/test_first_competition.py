"""Four real route controllers plus synthetic, bounded inter-round reset checks."""

from pathlib import Path
import subprocess
import sys
import types
import unittest
from unittest.mock import patch

from Competition import first_competition as core
from Competition import a_lower_test as al_route
from Competition import polarity_competition as polarity
from test_competition import Rig
from test_competition_routes import RouteRig

ROOT = Path(__file__).resolve().parents[1]


class MissionRig(RouteRig):
    def __init__(self, wrapped=False, **options):
        Rig.__init__(self, wrapped=wrapped)
        self.mission = core.CompetitionMission(self, self, self, self.messages.append, **options)
        self.mission.start((1, 1, 1, 1))
        self.controller = self.mission.current

    def feed(self, bits, ticks=1):
        result = None
        for unused in range(ticks):
            self.now = (self.now + core.POLL_MS) % self.PERIOD
            result = self.mission.step(tuple(map(int, bits)))
            self.controller = self.mission.current
        return result

    def begin_current(self):
        c = self.controller
        if self.mission.round_index in (0, 2):
            first_a = self.mission.round_index == 0
            self.feed("1111", 60 + al_route.START_FORWARD_MS // core.POLL_MS)
            self.feed("0000", 20)
            self.feed("1101" if first_a else "1110", 3)
            self.feed("1100", 5)
            self.feed("1111", 5)
            self.feed("1100", 5)
            self.until(lambda: self.diff_ms(self.now, c.departure_started) >= core.START_SIDE_IGNORE_MS)
            self.feed("0001" if first_a else "0010", core.SIDE_CONFIRMATIONS)
            self.pivot_to("COUNT_FIRST")
        else:
            self.feed("1111", 5)
            self.feed("1100", 5)
            self.feed("1111", 3)
            self.feed("1100", 5)

    def until(self, predicate, bits="1100", limit=900):
        for unused in range(limit):
            if predicate():
                return
            self.feed(bits)
            if self.mission.terminal:
                raise AssertionError(self.mission.terminal)
        raise AssertionError("Mission did not reach the expected synthetic stage")

    def visit_current(self, bay, take=False):
        if self.mission.round_index == 0:
            Rig.visit(self, bay, take)
        else:
            RouteRig.visit(self, bay, take)

    def finish_current(self):
        if self.mission.round_index == 0:
            return Rig.loading_and_home(self)
        return RouteRig.loading_and_home(self)

    def reset_to_next(self):
        if self.mission.state != "RESET_HOME":
            raise AssertionError("No next-round reset was started")
        previous = self.mission.round_index
        self.feed("1100", (core.HOME_RESET_AXLE_MS + core.PIVOT_STOP_MS) // core.POLL_MS)
        self.feed("0000", (core.PIVOT_MIN_MS + core.PIVOT_DARK_MS) // core.POLL_MS + 2)
        expected = (-core.PIVOT_DUTY, core.PIVOT_DUTY) if previous < 2 else (
            core.PIVOT_DUTY, -core.PIVOT_DUTY)
        if self.command != expected:
            raise AssertionError("Wrong physical home-reset pivot direction")
        self.until(lambda: self.mission.reset.started is not None)
        if self.command != (-core.HOME_RESET_REVERSE_DUTY,) * 2:
            raise AssertionError("Home reset did not reverse both wheels")
        self.feed("1111", core.HOME_RESET_CONFIRMATIONS)
        if self.mission.state != "PREPARE_NEXT":
            raise AssertionError("Unconfirmed starting pose")
        self.until(lambda: self.mission.round_index == previous + 1, "1111")


class FirstCompetitionTests(unittest.TestCase):
    def run_complete(self, wrapped=False):
        rig = MissionRig(wrapped=wrapped)
        visited = []
        for round_index in range(4):
            self.assertEqual(rig.mission.round_index, round_index)
            rig.begin_current()
            for bay in range(1, 7):
                rig.visit_current(bay, take=bay == 6)
            visited.append("A6L" if round_index == 0 else rig.controller.slots[5])
            result = rig.finish_current()
            self.assertEqual(rig.mission.completed_rounds, round_index + 1)
            if round_index < 3:
                self.assertIsNone(result)
                rig.reset_to_next()
        self.assertEqual(visited, ["A6L", "A6U", "B6L", "B6U"])
        self.assertEqual(sum(message.startswith("Direct bay link:") for message in rig.messages), 20)
        self.assertEqual(sum("Loading bay: backed up, turning 180 degrees" in message
                             for message in rig.messages), 3)
        self.assertEqual(result, "All four Competition routes complete; stopped")
        self.assertEqual(rig.mission.state, "DONE")
        self.assertEqual(rig.command, (0, 0))
        self.assertEqual([e[1] for e in rig.servo].count("CLOSE"), 4)
        self.assertEqual([e[1] for e in rig.servo].count("OPEN"), 7)  # Four drops, three preparations.
        rig.feed("1111", 500)
        self.assertEqual(rig.mission.completed_rounds, 4)
        self.assertEqual(rig.command, (0, 0))
        return rig

    def test_all_four_routes_in_order_with_three_physical_home_resets(self):
        self.run_complete()

    def test_complete_mission_across_tick_wrap(self):
        self.run_complete(wrapped=True)

    def first_round_done(self):
        rig = MissionRig()
        rig.begin_current()
        for bay in range(1, 7):
            rig.visit_current(bay, take=bay == 6)
        rig.finish_current()
        return rig

    def reverse_phase(self, rig):
        rig.feed("1100", (core.HOME_RESET_AXLE_MS + core.PIVOT_STOP_MS) // core.POLL_MS)
        rig.feed("0000", (core.PIVOT_MIN_MS + core.PIVOT_DARK_MS) // core.POLL_MS + 2)
        rig.until(lambda: rig.mission.reset.started is not None)

    def test_reset_stops_at_candidate_and_requires_consecutive_all_high_samples(self):
        rig = self.first_round_done()
        self.reverse_phase(rig)
        rig.feed("1111")
        self.assertEqual(rig.command, (0, 0))
        rig.feed("1100")
        self.assertEqual(rig.command, (-0.60, -0.60))
        rig.feed("1111", core.HOME_RESET_CONFIRMATIONS - 1)
        self.assertEqual(rig.mission.state, "RESET_HOME")
        rig.feed("1111")
        self.assertEqual(rig.mission.state, "PREPARE_NEXT")

    def test_reset_reverse_timeout_preserves_first_completed_round(self):
        rig = self.first_round_done()
        self.reverse_phase(rig)
        rig.feed("1100", core.HOME_RESET_TIMEOUT_MS // core.POLL_MS + 2)
        self.assertIn("Home reset timed out", rig.mission.terminal)
        self.assertEqual(rig.mission.completed_rounds, 1)
        self.assertEqual(rig.command, (0, 0))
        rig.feed("1111", 500)
        self.assertEqual(rig.mission.round_index, 0)

    def test_reset_pivot_timeout_cannot_start_reverse_or_next_round(self):
        rig = self.first_round_done()
        timeout = core.HOME_RESET_AXLE_MS + core.PIVOT_STOP_MS + core.PIVOT_TIMEOUT_MS
        rig.feed("0000", timeout // core.POLL_MS + 2)
        self.assertIn("Pivot LEFT timed out", rig.mission.terminal)
        self.assertEqual(rig.command, (0, 0))
        self.assertEqual(rig.mission.round_index, 0)

    def test_start_pose_lost_during_prepare_stops_without_next_round(self):
        rig = self.first_round_done()
        self.reverse_phase(rig)
        rig.feed("1111", core.HOME_RESET_CONFIRMATIONS)
        rig.feed("1100")
        self.assertIn("Start pose lost", rig.mission.terminal)
        self.assertEqual(rig.mission.round_index, 0)
        self.assertEqual(rig.command, (0, 0))

    def test_stop_in_pivot_reverse_and_preparation_never_restarts(self):
        for phase in ("PIVOT", "REVERSE", "PREPARE"):
            with self.subTest(phase=phase):
                rig = self.first_round_done()
                if phase != "PIVOT":
                    self.reverse_phase(rig)
                if phase == "PREPARE":
                    rig.feed("1111", core.HOME_RESET_CONFIRMATIONS)
                rig.mission.stop("Operator stop")
                rig.feed("1111", 500)
                self.assertEqual(rig.command, (0, 0))
                self.assertEqual(rig.mission.round_index, 0)
                self.assertEqual(rig.mission.terminal, "Operator stop")

    def test_preparation_wait_is_full_length_and_does_not_change_route_tuning(self):
        rig = self.first_round_done()
        self.reverse_phase(rig)
        rig.feed("1111", core.HOME_RESET_CONFIRMATIONS)
        prepared = rig.now
        rig.feed("1111", core.GRIPPER_WAIT_MS // core.POLL_MS - 1)
        self.assertEqual(rig.mission.round_index, 0)
        self.assertEqual(rig.command, (0, 0))
        rig.feed("1111")
        self.assertEqual(rig.mission.round_index, 1)
        self.assertEqual(rig.diff_ms(rig.now, prepared), core.GRIPPER_WAIT_MS)
        self.assertEqual(core.MAIN_FOLLOW_DUTY, 0.85)
        self.assertEqual(core.PIVOT_DUTY, 0.55)

    def test_servo_failure_preparing_next_round_stops(self):
        rig = self.first_round_done()
        self.reverse_phase(rig)
        rig.fail_on = "OPEN"
        with self.assertRaises(OSError):
            rig.feed("1111", core.HOME_RESET_CONFIRMATIONS)
        self.assertEqual(rig.command, (0, 0))
        self.assertEqual(rig.mission.completed_rounds, 1)

    def test_second_round_failure_does_not_continue_to_b_lower(self):
        rig = self.first_round_done()
        rig.reset_to_next()
        rig.feed("1100", 5)
        rig.feed("1100", rig.controller.profile["leg_timeout_ms"] // core.POLL_MS + 1)
        self.assertIn("Round 2 failed", rig.mission.terminal)
        self.assertEqual(rig.mission.completed_rounds, 1)
        self.assertEqual(rig.mission.round_index, 1)
        self.assertEqual(rig.command, (0, 0))

    def test_printed_success_without_completion_flag_is_a_failure(self):
        class FailedRoute:
            route_complete = False
            action = None
            stage = "STOPPED"

            def __init__(self, *args, **options):
                pass

            def start(self, pattern):
                return None

            def step(self, pattern):
                return "route test complete"

            def stop(self, message):
                pass

        rig = Rig()
        mission = core.CompetitionMission(rig, rig, rig, route_factories=(FailedRoute,) * 4)
        mission.start((1, 1, 1, 1))
        self.assertIn("Round 1 failed", mission.step((1, 1, 1, 1)))
        self.assertEqual(mission.completed_rounds, 0)

    def test_factory_error_on_start_is_latched_and_stops(self):
        def failing(*args, **options):
            raise OSError("Synthetic factory error")

        rig = Rig()
        mission = core.CompetitionMission(rig, rig, rig, route_factories=(failing,) * 4)
        with self.assertRaises(OSError):
            mission.start((1, 1, 1, 1))
        self.assertIsNotNone(mission.terminal)
        self.assertEqual(rig.command, (0, 0))

    def test_bad_initial_pose_and_invalid_live_reading_stop(self):
        rig = Rig()
        mission = core.CompetitionMission(rig, rig, rig)
        self.assertIn("Round start failed", mission.start((1, 1, 0, 0)))
        self.assertEqual(rig.command, (0, 0))
        rig = MissionRig()
        self.assertIn("Invalid", rig.mission.step((1, 2, 0, 0)))
        self.assertEqual(rig.command, (0, 0))

    def test_invalid_reset_configuration_and_test_bays_are_rejected(self):
        rig = Rig()
        for key, value in (("HOME_RESET_REVERSE_DUTY", 0), ("HOME_RESET_TIMEOUT_MS", -1),
                           ("HOME_RESET_CONFIRMATIONS", 0), ("HOME_RESET_AXLE_MS", 1 << 29)):
            with patch.object(core, key, value):
                with self.assertRaises(ValueError):
                    core.CompetitionMission(rig, rig, rig)
        with self.assertRaises(ValueError):
            core.CompetitionMission(rig, rig, rig, test_pickup_bays=(6, 6, 6))

    def test_runner_sensor_error_still_stops_and_never_opens_claw(self):
        rig = Rig()

        class Pin:
            def __init__(self):
                self.calls = 0

            def value(self):
                self.calls += 1
                if self.calls > 1:
                    raise OSError("Synthetic sensor fault")
                return 1

        with self.assertRaises(OSError):
            core.run_competition(tuple(Pin() for unused in range(4)), rig, rig, rig, rig.messages.append)
        self.assertEqual(rig.command, (0, 0))
        self.assertEqual(rig.servo, [])

    def test_failed_stop_is_reported_as_fault_instead_of_completion(self):
        rig = Rig()
        mission = core.CompetitionMission(rig, rig, rig)
        mission.route_complete = True
        with patch.object(rig, "stop", side_effect=OSError("Synthetic failed stop")):
            with self.assertRaises(OSError):
                mission.stop("All four routes complete")
        self.assertEqual(mission.state, "FAULT")
        self.assertFalse(mission.route_complete)
        self.assertIn("unconfirmed", mission.terminal)

    def test_direct_script_and_package_entry_share_one_core_module(self):
        # Stop at a fake hardware boundary in a fresh interpreter. No serial
        # device is used; imported route helpers must point at the running entry.
        for mode in ("script", "package"):
            script = """
import runpy, sys, types
from pathlib import Path
root = Path.cwd()
mode = sys.argv[1]
sys.path.insert(0, str(root / 'Competition'))
machine = types.ModuleType('machine')
def blocked(gpio, mode, pull):
    assert (gpio, mode, pull) == (22, blocked.IN, blocked.PULL_UP)
    raise RuntimeError('fake hardware boundary')
blocked.IN = 0
blocked.PULL_UP = 1
machine.Pin = blocked
machine.PWM = blocked
sys.modules['machine'] = machine
try:
    if mode == 'script':
        runpy.run_path(str(root / 'Competition/first_competition.py'), run_name='__main__')
    else:
        runpy.run_module('Competition.first_competition', run_name='__main__', alter_sys=True)
except RuntimeError as exc:
    assert str(exc) == 'fake hardware boundary', str(exc)
else:
    raise AssertionError('Entry did not reach the fake hardware boundary')
prefix = '' if mode == 'script' else 'Competition.'
shared = sys.modules[prefix + 'first_competition']
assert sys.modules[prefix + 'a_lower_test'].core is shared
assert sys.modules[prefix + 'route_common'].core is shared
polarity = sys.modules[prefix + 'polarity_competition']
assert polarity.core is shared and polarity.mission_module is shared
assert issubclass(polarity.PolarityMission, shared.CompetitionMission)
assert 'machine' in sys.modules
print('Single shared core:', mode)
"""
            result = subprocess.run([sys.executable, "-B", "-c", script, mode], cwd=ROOT,
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_gp22_starts_hall_mission_after_release_and_stops_on_press(self):
        rig = Rig()
        starts = []
        traces = []

        class Clock:
            def now_ms(self):
                return rig.now_ms()

            def diff_ms(self, newer, older):
                return rig.diff_ms(newer, older)

            def sleep_ms(self, duration):
                rig.now += duration
                if rig.now >= 3800:
                    raise KeyboardInterrupt

        class Pin:
            IN, PULL_UP = 0, 1

            def __init__(self, gpio, mode, pull=None):
                self.gpio = gpio

            def value(self):
                if self.gpio == 22:
                    # Held at boot, bounce, invalid-pose press, valid press, stop.
                    return int(not any(start <= rig.now < end for start, end in (
                        (0, 100), (170, 190), (220, 300), (430, 510), (3580, 3670))))
                return int(self.gpio != core.SENSOR_GPIOS[-1] or rig.now >= 400)

        def run_route(factory, pins, drive, clock, gripper, output, trace_interval_ms):
            self.assertIs(factory, polarity.PolarityMission)
            self.assertEqual(tuple(pin.value() for pin in pins), (1, 1, 1, 1))
            self.assertEqual(trace_interval_ms, 100)
            starts.append(rig.now)
            drive.write(0.5, 0.5)
            output("Hall bay A1L | baseline 1.900 V | entered; awaiting line end")
            output("Hall bay A1L | baseline 1.900 V | read 2.100 V: N")
            for index in range(polarity.ROUTE_TRACE_MAX_EVENTS + 1):
                output("Moving event %d" % index)
            for index in range(3):  # Identical samples: only the first is kept.
                output("%d ms | FL/FR/SL/SR=1100 | S | FOLLOW | Left=+0.600 Right=+0.600" % (1000 + index * 100))
            output("1300 ms | FL/FR/SL/SR=0100 | S | FOLLOW | Left=+0.700 Right=+0.500")
            while True:
                clock.sleep_ms(core.POLL_MS)

        def save_trace(messages):
            self.assertEqual(rig.command, (0, 0))
            traces.append(list(messages))

        def print_while_stopped(*args, **kwargs):
            self.assertEqual(rig.command, (0, 0))

        with (patch.dict(sys.modules, {"machine": types.SimpleNamespace(Pin=Pin, PWM=object())}),
              patch.object(core, "SystemClock", Clock),
              patch.object(core, "time", types.SimpleNamespace(sleep_ms=Clock().sleep_ms)),
              patch.object(core, "GRIPPER_OPEN_DEG", core.GRIPPER_OPEN_DEG),
              patch.object(core, "build_drive", return_value=rig),
              patch.object(core, "ServoGripper", return_value=rig) as servo,
              patch.object(polarity.common, "run_route", side_effect=run_route),
              patch.object(polarity, "_save_route_trace", side_effect=save_trace),
              patch.object(polarity, "MAX_SPEED_MODE", False),  # Keep tuned speeds in tests.
              patch("builtins.print", side_effect=print_while_stopped)):
            core.board_main()

        self.assertEqual(servo.call_args.args[2], 180)
        self.assertEqual(starts, [3560])
        self.assertEqual([event[:2] for event in rig.servo], [(560, "OPEN"), (560, "DOWN")])
        self.assertIn((3580, 0, 0), rig.commands)
        self.assertEqual(rig.command, (0, 0))
        self.assertEqual(len(traces), 1)
        trace = traces[0]
        self.assertEqual(trace[0], "Hall bay A1L | baseline 1.900 V | read 2.100 V: N")
        self.assertTrue(trace[-1].startswith("Trace: %d of " % polarity.ROUTE_TRACE_MAX_EVENTS))
        self.assertIn("2 of 4 samples kept", trace[-1])  # Duplicate samples dropped.
        self.assertTrue(trace[-2].endswith("# Stopped by button"))
        # Events are bounded and stamped; the oldest one fell off the front.
        events = [line for line in trace if " ms | # " in line]
        self.assertEqual(len(events), polarity.ROUTE_TRACE_MAX_EVENTS)
        self.assertNotIn("# Moving event 0", "\n".join(events))
        self.assertEqual([line for line in trace if "FL/FR/SL/SR" in line],
                         ["1000 ms | FL/FR/SL/SR=1100 | S | FOLLOW | Left=+0.600 Right=+0.600",
                          "1300 ms | FL/FR/SL/SR=0100 | S | FOLLOW | Left=+0.700 Right=+0.500"])

    def test_motion_trace_samples_noise_but_records_phase_change_and_stop(self):
        rig = Rig()

        class Controller:
            profile = {"name": "trace timing"}
            stage = "FOLLOW"
            action = None
            reverse_drive = types.SimpleNamespace(last=(0, 0))

            def __init__(self, drive, clock, gripper, output):
                self.drive = drive

            def start(self, pattern):
                return None

            def step(self, pattern):
                if rig.now == 130:
                    self.stage = "PIVOT"
                if rig.now == 220:
                    self.stop()
                    return "Done"
                wheels = (0.55, -0.55) if self.stage == "PIVOT" else (0.6, 0.6)
                self.reverse_drive.last = wheels
                self.drive.write(*wheels)

            def stop(self):
                self.reverse_drive.last = (0, 0)
                self.drive.stop()

        clock = types.SimpleNamespace(now_ms=rig.now_ms, diff_ms=rig.diff_ms,
                                      sleep_ms=lambda ms: setattr(rig, "now", rig.now + ms))
        pin = types.SimpleNamespace(value=lambda: rig.now // core.POLL_MS % 2)
        result = polarity.common.run_route(Controller, (pin,) * 4, rig, clock, rig,
                                           output=rig.messages.append, trace_interval_ms=100)
        self.assertEqual(result, "Done")
        samples = rig.messages[1:]
        self.assertEqual([int(line.split()[0]) for line in samples], [0, 100, 130, 220])
        self.assertIn("PIVOT", samples[2])
        self.assertIn("Left=+0.000 Right=+0.000", samples[3])


if __name__ == "__main__":
    unittest.main()
