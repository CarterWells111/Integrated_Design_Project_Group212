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

    def fill_until(self, tick, pattern):
        """Repeat the reading up to, but excluding, the specified tick."""
        self.add(pattern, tick - len(self.frames))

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


def replay_to_pickup_main_line():
    replay = Replay()
    replay.add("1100")
    replay.add("1111", 4)
    replay.add("0010", 5)  # A trailing edge of the start marker must not turn.
    replay.add("1100", 3000 // route.POLL_MS - len(replay.frames))
    replay.add("0010", 5)
    replay.add("0000", route.TURN_90_MIN_MS // route.POLL_MS)
    replay.add("1100", 7)
    return replay


def replay_to_return_uturn(pickup_return_pattern, *, late_alignment, early_sweeps):
    replay = replay_to_pickup_main_line()
    for _ in range(4):
        replay.add("1110", 9)
        replay.add("1100", 5)
    pickup_turn = replay.add("1110", 5)
    replay.add("1101", 5)  # Both front sensors still see the main line.
    replay.add("1001", 10)  # The front sensors leave the main line at different times.
    sixth_line = replay.add("1101", 8) - 7  # The next line is visible during the arc.
    replay.add("0101", 4)
    replay.add("1100", 2)  # A short front-only flash is not pickup alignment.
    replay.add("1001", 4)
    replay.add("1100", 8)  # Alignment inside the minimum must not stop the arc.
    pickup_turn_earliest = pickup_turn + 2000 // route.POLL_MS
    replay.fill_until(pickup_turn + route.TURN_90_MIN_MS // route.POLL_MS, "1001")
    replay.fill_until(pickup_turn_earliest, "1100")
    replay.add("1100")
    replay.add("1000", 4)  # One front sensor can flicker on the pickup line.
    replay.add("1100", 6)
    replay.add("0001", 4)  # A side still on white does not mark the pickup end.
    replay.add("1100")
    pickup_straight = replay.add("1100")
    replay.add("1000")  # Last front sensor is still on white.
    pickup_pivot = replay.add("0000", 3)
    for _ in range(early_sweeps):
        replay.add("1101", 7)
        replay.add("0000", 4)
    pickup_pivot_earliest = pickup_pivot + 2000 // route.POLL_MS
    if not late_alignment:
        replay.add("0010", 4)  # Left sensor sees the marking during the minimum.
        replay.add("0000", 3)
        replay.fill_until(pickup_pivot_earliest - 8, "0000")
        replay.add(pickup_return_pattern, 8)  # Do not stop before the time threshold.
    else:
        replay.fill_until(pickup_pivot_earliest, "0100")
        replay.add("1110", 2)  # A short left flash cannot qualify.
        replay.add("1100", 4)  # Both fronts alone cannot stop the turn.
        replay.add("1110", 4)  # A confirmed left high still needs clearance.
        replay.add("1100", 2)  # A brief left dropout cannot qualify.
        replay.add("1110")
        replay.add("0100", 3)  # Left is now clear; wait for the front pair.
        replay.add(pickup_return_pattern, 2)  # Hold when the alignment candidate appears.
        replay.add("1000")  # Resume turning if it disappears before confirmation.
    pickup_return = replay.add(pickup_return_pattern, 5)
    replay.add("0011")  # Brief loss on a straight must not turn.
    replay.add("1100")
    pickup_return_turn = replay.add("0011", 3)
    replay.add("1111", 5)
    replay.fill_until(pickup_return_turn + route.TURN_90_MIN_MS // route.POLL_MS, "0011")
    replay.add("1111")
    return_start = replay.add("1100", 5) - 4
    replay.add("1101", 7)
    replay.add("1100", 5)
    branch = replay.add("1101", 3)
    replay.add("0100")
    replay.add("1100", (500 + 150) // route.POLL_MS - 1)
    replay.add("0010")
    replay.add("1110", 5)  # A premature double-high must not finish the pivot.
    replay.add("0100", 1800 // route.POLL_MS)
    replay.add("1110", 2)
    replay.add("0100")  # A dropout resumes the pivot and resets exit confirmation.
    exit_at = replay.add("1110", 3)  # Exit while both fronts are still lit.
    unload_correction = replay.add("0100")
    replay.add("0000", 5)  # All low before reaching the unloading area.
    early_side_correction = replay.add("1101")
    replay.add("1111")
    replay.add("0011", 4)  # Front-only loss does not start the U-turn.
    marker_glitch = replay.add("1111")
    side_left_lost = replay.add("1001")  # Front pair suggests the opposite correction.
    side_right_lost = replay.add("0110")
    uturn = replay.add("0000")
    return (replay, pickup_straight, sixth_line, branch, marker_glitch, uturn, return_start,
            exit_at, unload_correction, side_left_lost, side_right_lost, early_side_correction,
            pickup_turn_earliest, pickup_return, pickup_return_turn)


class SlowLineDriveTests(unittest.TestCase):
    def test_departure_ignores_start_line_and_its_edges(self):
        replay = Replay()
        replay.add("1100", 3000 // route.POLL_MS)
        replay.add("0010", 6)  # One side can reach the marker first.
        replay.add("0011")
        right_correction = replay.add("0101", 6)
        left_correction = replay.add("1001", 8)
        replay.add("1100")  # Brief clearance does not arm the first corner.
        replay.add("0001", 6)
        cleared = replay.add("1100", 3)
        turn = replay.add("0010", 5) + 1
        replay.add("0000", 3)

        with self.assertRaisesRegex(AssertionError, "end of the replay"):
            replay.run()

        for tick in range(cleared + 1):
            left, right = replay.commands[tick]
            self.assertGreater(left, 0)
            self.assertGreater(right, 0)
        left, right = replay.commands[right_correction]
        self.assertGreater(left, route.FOLLOW_DUTY)
        self.assertLess(right, route.RIGHT_FOLLOW_DUTY)
        left, right = replay.commands[left_correction]
        self.assertLess(left, route.FOLLOW_DUTY)
        self.assertGreater(right, route.RIGHT_FOLLOW_DUTY)
        expected = (route.TURN_INNER_DUTY, route.TURN_OUTER_DUTY)
        self.assertEqual(replay.commands[turn], expected)
        self.assertEqual(replay.commands[turn + 1], expected)
        self.assertEqual([message for message in replay.messages if message.startswith("Turning")],
                         ["Turning LEFT"])

    def test_first_three_seconds_ignore_side_turn_signals_and_keep_front_steering(self):
        replay = Replay()
        replay.add("1100")
        front_correction = replay.add("0111")
        replay.add("1100", 3000 // route.POLL_MS - route.SIDE_CONFIRMATIONS - len(replay.frames))
        first_corner_signal = replay.add("0010")
        replay.add("0010", route.SIDE_CONFIRMATIONS * 2 - 1)
        replay.add("0000", 3)

        with self.assertRaisesRegex(AssertionError, "end of the replay"):
            replay.run()

        straight = (route.FOLLOW_DUTY, route.RIGHT_FOLLOW_DUTY)
        self.assertGreater(replay.commands[front_correction][0], straight[0])
        turn = 3000 // route.POLL_MS + route.SIDE_CONFIRMATIONS - 1
        for tick in range(first_corner_signal, turn):
            self.assertEqual(replay.commands[tick], straight)
        expected = (route.TURN_INNER_DUTY, route.TURN_OUTER_DUTY)
        self.assertEqual(replay.commands[turn], expected)
        self.assertEqual(replay.commands[turn + 1], expected)
        self.assertEqual([message for message in replay.messages if message.startswith("Turning")],
                         ["Turning LEFT"])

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
                self.check_complete_route(pattern, pickup_return_pattern=pattern)

    def test_pickup_uturn_stops_if_left_sweep_never_completes(self):
        for pattern, phase in (("1101", "WAIT LEFT HIGH"), ("1110", "WAIT LEFT LOW")):
            with self.subTest(pattern=pattern):
                replay, pickup, *_ = replay_to_return_uturn(
                    "1100", late_alignment=False, early_sweeps=0)
                pivot = pickup + 4
                replay.frames = replay.frames[:pivot + 1]
                timeout_ticks = 5000 // route.POLL_MS
                replay.add(pattern, timeout_ticks + 2)
                self.assertEqual(replay.run(), "Pickup U-turn timed out (%s); stopped" % phase)
                self.assertEqual(replay.index, pivot + timeout_ticks)
                self.assertEqual(replay.commands[replay.index - 1], (-.38, .38))
                self.assertEqual(replay.commands[replay.index], (0, 0))
                self.assertFalse(any("Pickup U-turn aligned" in msg for msg in replay.messages))

    def test_pickup_uturn_waits_for_left_sweep_and_confirms_fronts(self):
        for early_sweeps in (0, 1, 2):
            with self.subTest(early_sweeps=early_sweeps):
                self.check_complete_route("1100", pickup_return_pattern="1101",
                                          late_alignment=True, early_sweeps=early_sweeps)

    def check_complete_route(self, exit_pattern, *, pickup_return_pattern="1100",
                             late_alignment=False, early_sweeps=1):
        (replay, pickup, sixth_line, branch, glitch, uturn, start, exit_at, unload_correction,
         side_left_lost, side_right_lost, early_side_correction, pickup_turn_earliest,
         pickup_return, pickup_return_turn) = replay_to_return_uturn(
             pickup_return_pattern, late_alignment=late_alignment, early_sweeps=early_sweeps)
        replay.add("0100", 7)
        replay.add(exit_pattern, 7)  # Alignment inside the minimum cannot finish.
        replay.fill_until(uturn + 1 + 3600 // route.POLL_MS, "0111")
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
        replay.add("1101", 4)
        replay.fill_until(crossing + route.TURN_90_MIN_MS // route.POLL_MS, "0000")
        replay.add("1101")
        replay.add("0010")  # Left only does not identify the original corner.
        corner = replay.add("0001", 3)
        replay.add("1001")
        replay.add("1111", 4)
        replay.fill_until(corner + route.TURN_90_MIN_MS // route.POLL_MS, "1001")
        replay.add("1100", 4)
        replay.add("1101", 4)  # This pattern alone cannot finish.
        finish_crossing = replay.add("1111", 3)
        replay.add("1101", 2)
        replay.add("1100")
        finish = replay.add("1101", 3)

        self.assertEqual(replay.run(), "Start area marker detected; stopped")
        straight, right, uturn_drive = (.60, .60), (.429, .154), (-.3645, .3645)
        for tick in (pickup, aligned, uncleared_marker):
            self.assertEqual(replay.commands[tick], straight)
        for tick in (pickup + 2, pickup + 3):
            self.assertEqual(replay.commands[tick], (0, 0))
        self.assertEqual(replay.commands[pickup + 4], (-.38, .38))
        self.assertTrue(any("PICKUP SPUR | STRAIGHT" in message for message in replay.messages))
        hold_start = pickup_return - 4
        first_candidate = hold_start - 3 if late_alignment else hold_start
        self.assertTrue(all(replay.commands[tick] == (-.38, .38)
                            for tick in range(pickup + 4, first_candidate)))
        if late_alignment:
            self.assertEqual(replay.commands[hold_start - 3], (0, 0))
            self.assertEqual(replay.commands[hold_start - 2], (0, 0))
            self.assertEqual(replay.commands[hold_start - 1], (-.38, .38))
        self.assertTrue(all(replay.commands[tick] == (0, 0)
                            for tick in range(hold_start, pickup_return)))
        self.assertEqual(replay.commands[pickup_return], straight)
        if not late_alignment:
            self.assertEqual(pickup_return, pickup + 4 + 2000 // route.POLL_MS + 4)
        self.assertIn("FL/FR/SL/SR=0000 | PICKUP U-TURN | L=-0.380 R=+0.380", replay.messages)
        self.assertEqual([m for m in replay.messages if m.startswith("Branch ")],
                         ["Branch %d/5 (LEFT)" % count for count in range(1, 6)])
        pickup_pivot_command = (0, route.TURN_OUTER_DUTY)
        pickup_turn_start = pickup_turn_earliest - 2000 // route.POLL_MS
        self.assertLess(pickup_turn_start, sixth_line)
        self.assertTrue(all(replay.commands[tick] == pickup_pivot_command
                            for tick in range(pickup_turn_start, pickup_turn_earliest)))
        self.assertGreater(replay.commands[pickup_turn_earliest + 4][0], 0)
        for tick in (pickup_return_turn, crossing, corner):
            expected_arc = (.484, .154) if tick == corner else right
            self.assertTrue(all(replay.commands[i] == expected_arc
                                for i in range(tick, tick + route.TURN_90_MIN_MS // route.POLL_MS)))
        pickup_messages = [message for message in replay.messages if message.startswith("Pickup ")]
        self.assertEqual(pickup_messages[:4], ["Pickup branch aligned: driving to the line end",
                                               "Pickup line ended: starting U-turn",
                                               "Pickup U-turn left sensor lit: continuing to turn",
                                               "Pickup U-turn left sensor cleared: checking front pair"])
        self.assertTrue(pickup_messages[4].startswith("Pickup U-turn aligned after "))
        self.assertEqual(len(pickup_messages), 5)
        self.assertEqual(replay.commands[crossing], right)
        self.assertEqual(replay.commands[crossing + 1], right)
        pickup_pivot = [command for tick, command in replay.commands.items()
                        if tick < start and command[0] * command[1] < 0]
        self.assertGreater(len(pickup_pivot), 1)
        self.assertTrue(all(command == (-.38, .38) for command in pickup_pivot))
        self.assertEqual(replay.commands[corner], (.484, .154))
        self.assertEqual(replay.commands[corner + 1], (.484, .154))
        stop_at = branch + 500 // route.POLL_MS
        pivot_at = stop_at + 150 // route.POLL_MS
        self.assertEqual(replay.commands[branch], straight)
        self.assertEqual(replay.commands[branch + 1], (.60 + .02, .60 - .02))
        self.assertTrue(all(replay.commands[i] == straight for i in range(branch + 2, stop_at)))
        self.assertTrue(all(replay.commands[i] == (0, 0) for i in range(stop_at, pivot_at)))
        first_unload_hold = exit_at - 5
        self.assertTrue(all(replay.commands[i] == (.39, -.39)
                            for i in range(pivot_at, first_unload_hold)))
        for tick in (first_unload_hold, first_unload_hold + 1, exit_at - 2, exit_at - 1):
            self.assertEqual(replay.commands[tick], (0, 0))
        self.assertEqual(replay.commands[exit_at - 3], (.39, -.39))
        unload_straight = (.60 * .75, .60 * .75)
        self.assertEqual(replay.commands[exit_at], unload_straight)
        self.assertEqual(replay.commands[glitch], unload_straight)
        self.assertEqual(replay.commands[unload_correction], ((.60 + .02) * .75, (.60 - .02) * .75))
        self.assertEqual(replay.commands[early_side_correction], ((.60 + .10) * .75, (.60 - .10) * .75))
        self.assertEqual(replay.commands[side_left_lost], ((.60 + .10) * .75, (.60 - .10) * .75))
        self.assertEqual(replay.commands[side_right_lost], ((.60 - .10) * .75, (.60 + .10) * .75))
        self.assertTrue(all(replay.commands[i] == uturn_drive for i in range(uturn + 1, aligned)))
        self.assertEqual(replay.commands[return_correction], (.60 + .02, .60 - .02))
        self.assertEqual(aligned - (uturn + 1), 3600 // route.POLL_MS)
        self.assertEqual(replay.commands[uturn], (0, 0))
        self.assertEqual(replay.commands[finish_crossing], straight)
        self.assertEqual(replay.index, finish)
        self.assertEqual(replay.commands[finish], (0, 0))
        self.assertEqual(
            [message for message in replay.messages if message.startswith("Return right branch ")],
            ["Return right branch 1/2", "Return right branch 2/2"],
        )

        standalone = Replay()
        standalone.frames = replay.frames[start:]
        self.assertEqual(standalone.run(start_on_return=True), "Start area marker detected; stopped")
        self.assertEqual(standalone.index, finish - start)
        for tick in range(branch, finish + 1):
            self.assertEqual(standalone.commands[tick - start], replay.commands[tick],
                             "Unloading and return wheel commands differ at tick %d" % tick)
        self.assertIn("FL/FR/SL/SR=1101 | CORRECT RIGHT", standalone.messages)
        self.assertIn("FL/FR/SL/SR=0110 | CORRECT LEFT", standalone.messages)
