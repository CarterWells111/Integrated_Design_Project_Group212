"""Replay the powered line-test route with synthetic digital readings."""

import unittest

from hardware_tests import slow_line_drive as route


class Replay:
    def __init__(self):
        self.frames = []
        self.index = 0
        self.commands = {}
        self.messages = []

    def add(self, pattern, count=1):
        self.frames.extend([tuple(map(int, pattern))] * count)
        return len(self.frames) - 1

    def now_ms(self):
        return self.index * route.POLL_MS

    def diff_ms(self, now, before):
        return now - before

    def sleep_ms(self, duration):
        self.index += 1
        if self.index >= len(self.frames):
            raise AssertionError("Controller did not stop at the end of the replay")

    def write(self, left, right):
        self.commands[self.index] = (left, right)

    def stop(self):
        self.write(0, 0)

    def run(self, *, start_on_return=False):
        class Pin:
            def __init__(self, replay, channel):
                self.replay = replay
                self.channel = channel

            def value(self):
                return self.replay.frames[self.replay.index][self.channel]

        pins = tuple(Pin(self, channel) for channel in range(4))
        return route.run_slow_line(pins, self, self, self.messages.append, start_on_return=start_on_return)


def replay_to_return_uturn():
    replay = Replay()
    replay.add("1100")
    replay.add("1111", 4)
    replay.add("0010", 5)  # A trailing edge of the start marker must not turn.
    replay.add("1100")
    replay.add("0010", 5)
    replay.add("0000", route.TURN_90_ESTIMATE_MS // route.POLL_MS)
    replay.add("1100", 7)
    for _ in range(4):
        replay.add("1110", 9)
        replay.add("1100", 5)
    replay.add("1110", 5)
    replay.add("0001", route.TURN_90_ESTIMATE_MS // route.POLL_MS)
    replay.add("1101", 2)
    replay.add("0001")  # One dropout inside the pickup branch.
    pickup_straight = replay.add("1101")
    replay.add("0001", 3)
    replay.add("1100", 5)
    replay.add("0011")  # Brief loss on a straight must not turn.
    replay.add("1100")
    replay.add("0011", 3)
    replay.add("1111")
    return_start = replay.add("1100", 5) - 4
    replay.add("1101", 7)
    replay.add("1100", 5)
    branch = replay.add("1101", 3)
    replay.add("0100")
    replay.add("1100", (1000 + 150) // route.POLL_MS - 1)
    replay.add("0010")
    replay.add("1110", 5)  # A premature double-high must not finish the pivot.
    replay.add("0100", 1800 // route.POLL_MS)
    replay.add("1110", 2)
    replay.add("0100")  # A dropout resets exit confirmation.
    replay.add("1110", 6)
    exit_at = replay.add("1000")
    unload_correction = replay.add("0100")
    replay.add("0000", 5)  # All low before reaching the unloading area.
    early_side_correction = replay.add("1101")
    replay.add("1111")
    replay.add("0011", 4)  # Front-only loss does not start the U-turn.
    marker_glitch = replay.add("1111")
    side_left_lost = replay.add("1001")  # Front pair suggests the opposite correction.
    side_right_lost = replay.add("0110")
    uturn = replay.add("0000")
    return replay, pickup_straight, branch, marker_glitch, uturn, return_start, exit_at, unload_correction, side_left_lost, side_right_lost, early_side_correction


class SlowLineDriveTests(unittest.TestCase):
    def test_steering_ramps_and_returns_to_straight(self):
        replay = Replay()
        replay.add("1100")
        replay.add("0100", 8)
        replay.add("1000", 12)
        replay.add("1100", 8)
        with self.assertRaisesRegex(AssertionError, "end of the replay"):
            replay.run()
        left = [replay.commands[i][0] for i in range(len(replay.frames) - 1)]
        self.assertAlmostEqual(left[1], .62)
        self.assertAlmostEqual(left[5], .70)
        self.assertAlmostEqual(min(left), .50)
        self.assertLessEqual(max(abs(b - a) for a, b in zip(left, left[1:])), .03001)
        self.assertAlmostEqual(left[-1], .60)

    def test_alternating_errors_do_not_build_large_correction(self):
        replay = Replay()
        replay.add("1100")
        for _ in range(8):
            replay.add("0100")
            replay.add("1000")
        with self.assertRaisesRegex(AssertionError, "end of the replay"):
            replay.run()
        for tick in range(1, len(replay.frames) - 1):
            self.assertLessEqual(abs(replay.commands[tick][0] - .60), .02001)

    def test_complete_route_with_front_only_after_unloading_uturn(self):
        self.check_complete_route("1100")

    def test_complete_route_with_side_lamps_after_unloading_uturn(self):
        for pattern in ("1111", "1110", "1101"):
            with self.subTest(pattern=pattern):
                self.check_complete_route(pattern)

    def check_complete_route(self, exit_pattern):
        replay, pickup, branch, glitch, uturn, start, exit_at, unload_correction, side_left_lost, side_right_lost, early_side_correction = replay_to_return_uturn()
        replay.add("0100", 7)
        replay.add("0111")
        aligned = replay.add(exit_pattern)
        return_correction = replay.add("0110")
        if exit_pattern != "1100":
            replay.add("1111", 4)
            replay.add("1100")
            uncleared_marker = replay.add("1111", 4)
            replay.add("1100", 3)
        else:
            uncleared_marker = aligned
        crossing = replay.add("0011", 3)
        replay.add("0000")
        replay.add("1101")
        replay.add("0010")  # Left only does not identify the original corner.
        corner = replay.add("0001", 3)
        replay.add("1001")
        replay.add("1111", 4)
        replay.add("1100", 3)
        replay.add("1101", 4)  # This pattern alone cannot finish.
        finish_crossing = replay.add("1111", 3)
        replay.add("1101", 2)
        replay.add("1100")
        finish = replay.add("1101", 3)

        self.assertEqual(replay.run(), "Start area marker detected; stopped")
        straight, right, uturn_drive = (.60, .60), (.154, .429), (.3645, -.3645)
        for tick in (pickup, aligned, uncleared_marker):
            self.assertEqual(replay.commands[tick], straight)
        self.assertEqual(replay.commands[crossing], right)
        self.assertEqual(replay.commands[corner], (.154, .484))
        self.assertEqual(replay.commands[corner + 1], (.154, .484))
        stop_at = branch + 1000 // route.POLL_MS
        pivot_at = stop_at + 150 // route.POLL_MS
        self.assertEqual(replay.commands[branch], straight)
        self.assertEqual(replay.commands[branch + 1], (.60 + .02, .60 - .02))
        self.assertTrue(all(replay.commands[i] == straight for i in range(branch + 2, stop_at)))
        self.assertTrue(all(replay.commands[i] == (0, 0) for i in range(stop_at, pivot_at)))
        self.assertTrue(all(replay.commands[i] == (-.39, .39) for i in range(pivot_at, exit_at)))
        unload_straight = (.60 * .75, .60 * .75)
        self.assertEqual(replay.commands[exit_at], unload_straight)
        self.assertEqual(replay.commands[glitch], unload_straight)
        self.assertEqual(replay.commands[unload_correction], ((.60 + .02) * .75, (.60 - .02) * .75))
        self.assertEqual(replay.commands[early_side_correction], ((.60 - .10) * .75, (.60 + .10) * .75))
        self.assertEqual(replay.commands[side_left_lost], ((.60 - .10) * .75, (.60 + .10) * .75))
        self.assertEqual(replay.commands[side_right_lost], ((.60 + .10) * .75, (.60 - .10) * .75))
        self.assertEqual(replay.commands[aligned - 1], uturn_drive)
        self.assertEqual(replay.commands[return_correction], (.60 + .02, .60 - .02))
        self.assertEqual(aligned, uturn + 9)
        self.assertEqual(replay.commands[uturn], (0, 0))
        self.assertEqual(replay.commands[finish_crossing], straight)
        self.assertEqual(replay.index, finish)
        self.assertEqual(replay.commands[finish], (0, 0))
        self.assertEqual(
            [message for message in replay.messages if message.startswith("Return right branch ")],
            ["Return right branch 1/2", "Return right branch 2/2"],
        )

        standalone = Replay()
        standalone_stop = branch + 700 // route.POLL_MS
        removed = stop_at - standalone_stop
        standalone.frames = replay.frames[start:standalone_stop] + replay.frames[stop_at:]
        self.assertEqual(standalone.run(start_on_return=True), "Start area marker detected; stopped")
        self.assertEqual(standalone.commands[standalone_stop - start], (0, 0))
        self.assertEqual(standalone.commands[pivot_at - start - removed], (-.39, .39))
        self.assertEqual(standalone.commands[finish - start - removed], (0, 0))
