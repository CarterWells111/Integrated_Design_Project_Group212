"""Timed gripper integration with synthetic readings and fake PWM only."""

import contextlib
import io
from pathlib import Path
import runpy
import sys
import types
import unittest
from unittest.mock import patch


ROOT = Path(__file__).resolve().parents[1]
integrated = types.SimpleNamespace(**runpy.run_path(
    str(ROOT / "gripper_test_1123/slow_line_drive_gripper.py")))
baseline_tests = runpy.run_path(str(ROOT / "tests/test_slow_line_drive.py"))


class TimedMessages(list):
    def __init__(self, replay):
        super().__init__()
        self.replay = replay
        self.ticks = {}

    def append(self, value):
        self.ticks[value] = self.replay.index
        super().append(value)


def baseline_route():
    """Reuse the original complete replay without altering its assertions."""
    replay_class = baseline_tests["Replay"]
    original_run = replay_class.run
    captured = []

    def record(replay, *, start_on_return=False):
        replay.messages = TimedMessages(replay)
        result = original_run(replay, start_on_return=start_on_return)
        if not start_on_return:
            captured.append(replay)
        return result

    replay_class.run = record
    try:
        baseline_tests["SlowLineDriveTests"]().test_complete_route_with_pivots_and_bay_exits()
    finally:
        replay_class.run = original_run
    return captured[0]


class FakeGripper:
    def __init__(self, replay, failing=None):
        self.replay = replay
        self.events = []
        self.failing = failing

    def command(self, action):
        self.events.append((action, self.replay.index))
        if action == self.failing:
            raise OSError("synthetic servo failure")

    def close(self):
        self.command("CLOSE")

    def open(self):
        self.command("OPEN")


class GripperRouteTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.original = baseline_route()
        cls.pickup = cls.original.messages.ticks["Loading bay line ended: backing up"]
        cls.dropoff = cls.original.messages.ticks["Dropoff forward done: reversing to the main line"]

    def prepare(self, failing=None):
        replay = baseline_tests["Replay"]()
        mapping = {}
        waits = integrated.GRIPPER_WAIT_MS // integrated.POLL_MS
        for tick, pattern in enumerate(self.original.frames):
            mapping[tick] = len(replay.frames)
            replay.frames.append(pattern)
            if tick in (self.pickup, self.dropoff):
                replay.frames.extend([pattern] * waits)
        gripper = FakeGripper(replay, failing)

        class Pin:
            def __init__(self, channel):
                self.channel = channel

            def value(self):
                return replay.frames[replay.index][self.channel]

        pins = tuple(Pin(channel) for channel in range(4))
        return replay, mapping, gripper, pins

    def test_complete_route_matches_original_outside_two_three_second_stops(self):
        replay, mapping, gripper, pins = self.prepare()
        self.assertEqual(integrated.run_slow_line(
            pins, replay, replay, replay.messages.append, gripper=gripper),
            "Start area marker detected; stopped")
        self.assertEqual(gripper.events, [
            ("CLOSE", mapping[self.pickup]), ("OPEN", mapping[self.dropoff])])
        self.assertEqual(replay.index, self.original.index + 600)
        for tick, command in self.original.commands.items():
            self.assertEqual(replay.commands[mapping[tick]], command, "original tick %d" % tick)
        for _, start in gripper.events:
            for tick in range(start, start + 300):
                self.assertEqual(replay.commands[tick], (0, 0))
            self.assertEqual(replay.commands[start + 300], (0, 0))
            self.assertEqual(replay.commands[start + 314], (0, 0))
            self.assertEqual(replay.commands[start + 315], (-.50, -.50))
        self.assertFalse(any("grip verified" in message.lower() for message in replay.messages))

    def test_stop_during_either_wait_keeps_both_wheels_zero(self):
        class OperatorStop(Exception):
            pass

        for stage in ("CLOSE", "OPEN"):
            with self.subTest(stage=stage):
                replay, mapping, gripper, pins = self.prepare()
                first_tick = mapping[self.pickup if stage == "CLOSE" else self.dropoff]
                stop_at = first_tick + 50
                original_sleep = replay.sleep_ms

                def stop_when_requested(duration):
                    if replay.index >= stop_at:
                        raise OperatorStop
                    original_sleep(duration)

                replay.sleep_ms = stop_when_requested
                with self.assertRaises(OperatorStop):
                    integrated.run_slow_line(
                        pins, replay, replay, replay.messages.append, gripper=gripper)
                self.assertEqual(replay.index, stop_at)
                self.assertEqual(gripper.events[-1][0], stage)
                self.assertEqual(len(gripper.events), 1 if stage == "CLOSE" else 2)
                self.assertTrue(all(replay.commands[tick] == (0, 0)
                                    for tick in range(first_tick, stop_at + 1)))

    def test_servo_command_failure_stops_without_starting_exit(self):
        for command in ("CLOSE", "OPEN"):
            with self.subTest(command=command):
                replay, mapping, gripper, pins = self.prepare(failing=command)
                with self.assertRaisesRegex(OSError, "synthetic servo failure"):
                    integrated.run_slow_line(
                        pins, replay, replay, replay.messages.append, gripper=gripper)
                self.assertEqual(gripper.events[-1][0], command)
                self.assertEqual(replay.commands[replay.index], (0, 0))
                self.assertEqual(replay.index, mapping[self.pickup if command == "CLOSE" else self.dropoff])

    def test_startup_opens_on_every_run_and_keeps_wheels_stopped_for_three_seconds(self):
        class Clock:
            now = 0

            def now_ms(self):
                return self.now

            def diff_ms(self, now, before):
                return now - before

            def sleep_ms(self, duration):
                self.now += duration

        class Drive:
            stops = 0

            def stop(self):
                self.stops += 1

        clock, drive = Clock(), Drive()
        servo = types.SimpleNamespace(open=lambda: opens.append(clock.now))
        opens = []
        for _ in range(2):
            integrated.open_gripper_before_route(servo, drive, clock, lambda message: None)
        self.assertEqual(opens, [0, 3000])
        self.assertEqual(clock.now, 6000)
        self.assertEqual(drive.stops, 604)

    def test_startup_interruption_and_open_error_leave_wheels_stopped(self):
        for failure in (KeyboardInterrupt, OSError):
            with self.subTest(failure=failure):
                class Clock:
                    def now_ms(self):
                        return 0

                    def diff_ms(self, now, before):
                        return now - before

                    def sleep_ms(self, duration):
                        raise KeyboardInterrupt

                calls = []

                def open_servo():
                    calls.append("open")
                    if failure is OSError:
                        raise OSError("servo error")

                drive = types.SimpleNamespace(stop=lambda: calls.append("stop"))
                servo = types.SimpleNamespace(open=open_servo)
                with self.assertRaises(failure):
                    integrated.open_gripper_before_route(servo, drive, Clock(), lambda message: None)
                self.assertEqual(calls[-1], "stop")
                self.assertEqual(calls.count("open"), 1)

    def test_console_start_opens_before_driving_and_q_does_not_restart(self):
        now = [0]
        events = []

        class Pin:
            IN, PULL_UP = 0, 1

            def __init__(self, gpio, *args):
                self.gpio = gpio

            def value(self):
                return 1

        class Clock:
            def now_ms(self):
                return now[0]

            def diff_ms(self, current, before):
                return current - before

        class Servo:
            def __init__(self, *args):
                pass

            def open(self):
                events.append(("open", now[0]))

        commands = iter(("", "invalid", " START ", "q"))
        drive = types.SimpleNamespace(stop=lambda: events.append(("stop", now[0])))

        def sleep_ms(duration):
            now[0] += duration

        def route(*args, **kwargs):
            events.append(("route", now[0]))
            return "route done"

        settings = integrated.board_main.__globals__
        with patch.dict(sys.modules, {"machine": types.SimpleNamespace(Pin=Pin, PWM=object)}):
            with patch.dict(settings, {
                "input": lambda prompt: next(commands), "print": lambda *args: None,
                "time": types.SimpleNamespace(sleep_ms=sleep_ms), "SystemClock": Clock,
                "ServoGripper": Servo, "build_drive": lambda *args, **kwargs: drive,
                "run_slow_line": route,
            }):
                integrated.board_main()
        self.assertEqual([event for event in events if event[0] != "stop"],
                         [("open", 0), ("route", 3000)])
        self.assertEqual(events[-1], ("stop", 3000))

    def test_unmeasured_angles_prevent_board_start(self):
        output = io.StringIO()
        self.assertEqual((integrated.GRIPPER_OPEN_DEG, integrated.GRIPPER_CLOSED_DEG), (260, 270))
        settings = integrated.board_main.__globals__
        original = settings["GRIPPER_OPEN_DEG"], settings["GRIPPER_CLOSED_DEG"]
        try:
            settings["GRIPPER_OPEN_DEG"] = None
            settings["GRIPPER_CLOSED_DEG"] = None
            with contextlib.redirect_stdout(output):
                integrated.board_main()
        finally:
            settings["GRIPPER_OPEN_DEG"], settings["GRIPPER_CLOSED_DEG"] = original
        self.assertIn("No hardware was enabled", output.getvalue())

    def test_servo_pwm_mapping_and_invalid_configuration(self):
        created = []

        class Pin:
            def __init__(self, gpio):
                self.gpio = gpio
                created.append(gpio)

        class PWM:
            def __init__(self, pin):
                self.values = []

            def duty_u16(self, value):
                self.values.append(value)

            def freq(self, value):
                self.frequency = value

        for angles in ((None, None), (-1, 90), (0, 271), (0, float("nan")),
                       (0, float("inf")), (True, 90), (20, 20)):
            with self.assertRaises(ValueError):
                integrated.ServoGripper(Pin, PWM, *angles)
        self.assertEqual(created, [])
        servo = integrated.ServoGripper(
            Pin, PWM, integrated.GRIPPER_OPEN_DEG, integrated.GRIPPER_CLOSED_DEG)
        self.assertEqual(created, [15])
        self.assertEqual(servo.pwm.values, [0])
        servo.close()
        self.assertEqual(servo.pwm.values[-1], int(2500 * 65535 / 20000))
        self.assertEqual(servo.last_command, 270)
        servo.open()
        self.assertEqual(servo.pwm.values[-1], int((500 + 260 * 2000 / 270) * 65535 / 20000))
        self.assertEqual(servo.last_command, 260)
        self.assertEqual(servo.pwm.frequency, 50)

    def test_wait_uses_clock_difference_and_resets_motion_start(self):
        class Clock:
            def diff_ms(self, now, before):
                return (now - before + 32768) % 65536 - 32768

        class Drive:
            def stop(self):
                pass

        class Servo:
            def close(self):
                pass

        timestamps = []

        class Motion:
            label = "ORIGINAL"

            def __init__(self, now):
                timestamps.append(now)

            def step(self, *args):
                return None

        action = integrated._GripThenMove(Servo(), "CLOSE", Motion, 65000)
        for now in (65000, (65000 + 2999) % 65536):
            action.step(Drive(), Clock(), now, (0, 0, 0, 0), lambda message: None)
            self.assertEqual(timestamps, [])
        now = (65000 + 3000) % 65536
        action.step(Drive(), Clock(), now, (0, 0, 0, 0), lambda message: None)
        self.assertEqual(timestamps, [now])


if __name__ == "__main__":
    unittest.main()
