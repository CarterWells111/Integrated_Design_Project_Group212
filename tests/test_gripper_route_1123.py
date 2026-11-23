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

    def tilt_down(self):
        self.command("DOWN")

    def tilt_carry(self):
        self.command("UP")


class GripperRouteTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.original = baseline_route()
        cls.pickup = cls.original.messages.ticks["Loading bay line ended: backing up"]
        cls.dropoff = cls.original.messages.ticks["Dropoff forward done: reversing to the main line"]

    def setUp(self):
        # The recorded replays have no frames for the extra drive to the box; each test
        # runs without it except the test that checks it.
        route_globals = integrated.run_slow_line.__globals__
        saved = dict((k, route_globals[k]) for k in ("PICKUP_END_FORWARD_MS", "LOADING_REVERSE_MS"))
        # The recorded route backs up 800 ms before its 180-degree turn.
        route_globals.update(PICKUP_END_FORWARD_MS=0, LOADING_REVERSE_MS=800)
        for key, value in (("DROPOFF_FORWARD_MS", 1000), ("DROPOFF_RELEASE_MS", 1500),
                           ("DROPOFF_EXIT_PAUSE_MS", 150)):
            saved[key] = route_globals[key]
            route_globals[key] = value  # The recorded route's dropoff timing.
        saved["MAIN_FOLLOW_DUTY"] = route_globals["MAIN_FOLLOW_DUTY"]
        route_globals["MAIN_FOLLOW_DUTY"] = route_globals["FOLLOW_DUTY"]  # Recorded at 0.60.
        saved["TURN_180_LINE"] = route_globals["TURN_180_LINE"]
        route_globals["TURN_180_LINE"] = 2  # The recorded turn passes two lines.
        self.addCleanup(route_globals.update, saved)

    def test_pickup_drives_forward_before_closing(self):
        route_globals = integrated.run_slow_line.__globals__
        route_globals["PICKUP_END_FORWARD_MS"] = 300
        replay, mapping, gripper, pins = self.prepare()
        # Repeat the line-end reading so the replay covers the extra 300 ms.
        end = mapping[self.pickup]
        replay.frames[end + 1:end + 1] = [replay.frames[end]] * 30
        try:
            integrated.run_slow_line(pins, replay, replay, replay.messages.append, gripper=gripper)
        except AssertionError:
            pass  # The rest of the replay is offset by the extra frames.
        self.assertEqual(gripper.events[0], ("CLOSE", end + 30))
        for tick in range(end + 1, end + 30):
            self.assertEqual(replay.commands[tick], (.60, .60))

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
        # Compare with the original route, so disable the bay-only pivot and steering changes.
        # The module was loaded with runpy, so patch the globals the route code reads.
        route_globals = integrated.run_slow_line.__globals__
        saved = dict((k, route_globals[k]) for k in ("BAY_PIVOT_EXTRA_MS", "BAY_ONE_SIDE_STEER",
                                                      "PICKUP_END_FORWARD_MS"))
        route_globals.update(BAY_PIVOT_EXTRA_MS=0, BAY_ONE_SIDE_STEER=route_globals["ONE_SIDE_STEER"],
                             PICKUP_END_FORWARD_MS=0)
        self.addCleanup(route_globals.update, saved)
        replay, mapping, gripper, pins = self.prepare()
        self.assertEqual(integrated.run_slow_line(
            pins, replay, replay, replay.messages.append, gripper=gripper),
            "Start area marker detected; stopped")
        step = integrated.TILT_STEP_MS // integrated.POLL_MS
        # Pickup: close, tilt up once turned around. Dropoff: tilt down, then open.
        turned = replay.messages.index("Loading bay turn done: driving back to the main line")
        self.assertEqual([e[0] for e in gripper.events], ["CLOSE", "UP", "DOWN", "OPEN"])
        self.assertEqual(gripper.events[0], ("CLOSE", mapping[self.pickup]))
        self.assertGreater(gripper.events[1][1], mapping[self.pickup] + 300)
        self.assertEqual(replay.messages[turned + 1], "Gripper: tilt up to carry commanded")
        self.assertEqual(gripper.events[2:], [
            ("DOWN", mapping[self.dropoff]), ("OPEN", mapping[self.dropoff] + step)])
        self.assertEqual(replay.index, self.original.index + 600)
        for tick, command in self.original.commands.items():
            self.assertEqual(replay.commands[mapping[tick]], command, "original tick %d" % tick)
        for start in (mapping[self.pickup], mapping[self.dropoff]):
            for tick in range(start, start + 300):
                self.assertEqual(replay.commands[tick], (0, 0))
            self.assertEqual(replay.commands[start + 300], (0, 0))
            self.assertEqual(replay.commands[start + 314], (0, 0))
            self.assertEqual(replay.commands[start + 315], (-.50, -.50))
        self.assertFalse(any("grip verified" in message.lower() for message in replay.messages))

    def test_bay_pivot_turns_extra_and_bay_steering_is_firmer(self):
        replay, mapping, gripper, pins = self.prepare()
        replay.messages = TimedMessages(replay)
        integrated.run_slow_line(pins, replay, replay, replay.messages.append, gripper=gripper)
        extra = integrated.BAY_PIVOT_EXTRA_MS // integrated.POLL_MS
        done = replay.messages.ticks["Loading bay pivot done: driving to the line end"]
        for tick in range(done - extra, done):
            self.assertEqual(replay.commands[tick], (-.50, .50))
        self.assertGreater(integrated.BAY_ONE_SIDE_STEER, integrated.ONE_SIDE_STEER)

    def test_180_turn_stops_on_late_second_line_or_third_line(self):
        route_globals = integrated.run_slow_line.__globals__
        Pivot = route_globals["_Pivot"]

        class Clock:
            def diff_ms(self, a, b):
                return a - b

        def run(contacts):
            """contacts: (start_ms, end_ms) front-line touches; return ms when DONE."""
            pivot = Pivot("LEFT", 0, axle_ms=0, line_number=3, merge_ms=400, timeout_ms=8000,
                          late_ms=route_globals["TURN_180_LATE_MS"])
            drive = types.SimpleNamespace(write=lambda l, r: None, stop=lambda: None)
            for t in range(0, 8000, 10):
                on = any(a <= t < b for a, b in contacts)
                pattern = (1, 1, 0, 0) if on or t < 100 else (0, 0, 0, 0)
                if pivot.step(drive, Clock(), t, pattern, lambda m: None) == "DONE":
                    return t
            return None

        # Main line, neighbouring line, own line: stops on the third.
        self.assertEqual(run([(1300, 1500), (2500, 2700), (3700, 3900)]), 3700)
        # No main-line touch: own line is the second, late, so stop there (no 360 overshoot).
        self.assertEqual(run([(1300, 1500), (3900, 4100)]), 3900)
        # An early second line (2.5 s) is not the own line, even if still touched at 3 s.
        self.assertEqual(run([(1300, 1500), (2500, 3300), (3900, 4100)]), 3900)

    def test_servo_gripper_drives_tilt_on_gp13(self):
        duties = {}

        class Pin:
            def __init__(self, gpio):
                self.gpio = gpio

        class PWM:
            def __init__(self, pin):
                self.gpio = pin.gpio

            def freq(self, hz):
                pass

            def duty_u16(self, duty):
                duties[self.gpio] = duty

        servo = integrated.ServoGripper(Pin, PWM, integrated.GRIPPER_OPEN_DEG,
                                        integrated.GRIPPER_CLOSED_DEG,
                                        tilt_gpio=integrated.TILT_GPIO)
        self.assertEqual((integrated.TILT_GPIO, integrated.TILT_DOWN_DEG,
                          integrated.TILT_CARRY_DEG), (13, 15, 0))
        servo.tilt_down()
        self.assertEqual(servo.last_tilt, 15)
        down = duties[13]
        servo.tilt_carry()
        self.assertEqual(servo.last_tilt, 0)
        self.assertLess(duties[13], down)
        self.assertEqual(duties[13], int(500 * 65535 / 20000))
        servo.close()
        self.assertEqual(servo.last_command, integrated.GRIPPER_CLOSED_DEG)
        with self.assertRaises(ValueError):
            integrated.ServoGripper(Pin, PWM, 180, 195, tilt_gpio=15)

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
                # Stopped before the second step of the wait.
                self.assertEqual(gripper.events[-1][0], "CLOSE" if stage == "CLOSE" else "DOWN")
                self.assertEqual(len(gripper.events), 1 if stage == "CLOSE" else 3)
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
                step = integrated.TILT_STEP_MS // integrated.POLL_MS
                self.assertEqual(replay.index, mapping[self.pickup] if command == "CLOSE"
                                 else mapping[self.dropoff] + step)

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
            def __init__(self, *args, **kwargs):
                self.tilt_gpio = kwargs.get("tilt_gpio")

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
        self.assertEqual((integrated.GRIPPER_OPEN_DEG, integrated.GRIPPER_CLOSED_DEG), (170, 195))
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
        self.assertEqual(servo.pwm.values[-1], int((500 + 195 * 2000 / 270) * 65535 / 20000))
        self.assertEqual(servo.last_command, integrated.GRIPPER_CLOSED_DEG)
        servo.open()
        self.assertEqual(servo.pwm.values[-1], int((500 + 170 * 2000 / 270) * 65535 / 20000))
        self.assertEqual(servo.last_command, 170)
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
