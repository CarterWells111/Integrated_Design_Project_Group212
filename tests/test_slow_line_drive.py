"""Replay the powered line-test route with synthetic digital readings."""

import unittest

from hardware_tests import slow_line_drive as route

STOP = (0, 0)
STRAIGHT = (.60, .60)
PIVOT_LEFT = (-route.PIVOT_DUTY, route.PIVOT_DUTY)
PIVOT_RIGHT = (route.PIVOT_DUTY, -route.PIVOT_DUTY)
BACK = -route.REVERSE_DUTY
PAUSE_TICKS = route.PIVOT_STOP_MS // route.POLL_MS
ALIGN_TICKS = route.AXLE_ALIGN_MS // route.POLL_MS
# Ticks from the start of a pivot until the line can first count.
PIVOT_TICKS = (route.AXLE_ALIGN_MS + route.PIVOT_STOP_MS + route.PIVOT_MIN_MS) // route.POLL_MS


class Replay:
    def __init__(self):
        self.frames = []
        self.index = 0
        self.commands = {}
        self.messages = []

    def add(self, pattern, count=1):
        """Append readings and return the index of the last one."""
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

    def pivot(self, started, during, aligned):
        """Readings for a pivot that starts at a tick; return the tick it completes."""
        self.fill_until(started + PIVOT_TICKS, during)
        return self.add(aligned, route.PIVOT_CONFIRMATIONS)


def replay_to_loading_line_end():
    """Start, first corner pivot, five left branches, loading bay pivot, line end."""
    replay = Replay()
    replay.add("1100")
    replay.add("1111", 4)  # Start box marker.
    replay.add("0010", 5)  # A trailing edge of the start marker must not turn.
    replay.fill_until(route.START_SIDE_IGNORE_MS // route.POLL_MS, "1100")
    corner = replay.add("0010", route.SIDE_CONFIRMATIONS)
    corner_done = replay.pivot(corner, "0010", "1110")
    replay.add("1110", 3)  # The left sensor is still on the line just left.
    replay.add("1100", 5)
    for _ in range(4):
        replay.add("1110", 5)
        replay.add("1100", 5)
    bay_pivot = replay.add("1110", 5)
    replay.add("1111", 20)  # Fronts still on the main line.
    replay.add("0011", 10)
    bay_done = replay.pivot(bay_pivot, "0011", "1111")  # Sides on the main line.
    replay.add("1111", 5)
    replay.add("1000")
    # 17 Nov run 9: slipping off just after the pivot, even past the minimum, is not the end.
    early_loss = replay.add("0000", route.PICKUP_SPUR_MIN_MS // route.POLL_MS + 20)
    replay.add("1100", route.PICKUP_SPUR_MIN_MS // route.POLL_MS)
    replay.add("1000", 2)
    line_end = replay.add("0000", route.MARKER_CONFIRMATIONS)
    replay.early_loss = early_loss
    return replay, corner, corner_done, bay_pivot, bay_done, line_end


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
        turn = replay.add("0010", route.SIDE_CONFIRMATIONS)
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
        self.assertEqual(replay.commands[turn - 1], STRAIGHT)
        self.assertEqual(replay.commands[turn], STRAIGHT)  # Axle drive before the pivot.
        self.assertEqual([m for m in replay.messages if m.startswith("Corner")],
                         ["Corner: pivoting LEFT"])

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

        self.assertGreater(replay.commands[front_correction][0], STRAIGHT[0])
        turn = 3000 // route.POLL_MS + route.SIDE_CONFIRMATIONS - 1
        for tick in range(first_corner_signal, turn):
            self.assertEqual(replay.commands[tick], STRAIGHT)
        self.assertEqual(replay.commands[turn], STRAIGHT)  # Axle drive before the pivot.
        self.assertEqual([m for m in replay.messages if m.startswith("Corner")],
                         ["Corner: pivoting LEFT"])

    def test_steering_ramps_firmly_and_fades_past_the_line_edge(self):
        replay = Replay()
        replay.add("1100")
        replay.add("0100", 8)
        replay.add("1000", 12)
        back_on = replay.add("1100")  # Both fronts back: keep correcting, fading out.
        replay.add("1100", 7)
        with self.assertRaisesRegex(AssertionError, "end of the replay"):
            replay.run()
        left = [replay.commands[i][0] for i in range(len(replay.frames) - 1)]
        self.assertAlmostEqual(left[1], .64)
        self.assertAlmostEqual(left[3], .72)
        self.assertAlmostEqual(max(left), .60 + route.ONE_SIDE_STEER)
        self.assertAlmostEqual(min(left), .60 - route.ONE_SIDE_STEER)
        self.assertAlmostEqual(left[back_on], .60 - route.ONE_SIDE_STEER + route.STEER_STEP)
        self.assertLessEqual(max(abs(b - a) for a, b in zip(left, left[1:])), route.STEER_RAMP + 1e-9)
        self.assertAlmostEqual(left[-1], .60)

    def test_alternating_errors_stay_bounded_and_gradual(self):
        replay = Replay()
        replay.add("1100")
        for _ in range(8):
            replay.add("0100")
            replay.add("1000")
        with self.assertRaisesRegex(AssertionError, "end of the replay"):
            replay.run()
        left = [replay.commands[i][0] for i in range(len(replay.frames) - 1)]
        self.assertLessEqual(max(abs(x - .60) for x in left), route.STEER_RAMP + 1e-9)

    def test_fast_pivot_counts_fronts_lit_separately_within_window(self):
        """17 Nov run 4: the sweep lit FR then FL without a sampled 1100."""
        replay = Replay()
        replay.add("1100")
        replay.add("1111", 3)
        replay.fill_until(3000 // route.POLL_MS, "1100")
        corner = replay.add("0010", route.SIDE_CONFIRMATIONS)
        replay.fill_until(corner + ALIGN_TICKS + PAUSE_TICKS
                          + route.PIVOT_MIN_MS // route.POLL_MS, "0000")
        replay.add("0100")  # One front alone keeps turning.
        replay.add("0000", 20)  # Too long a gap: the next lone front still keeps turning.
        replay.add("1000")
        done = replay.add("0100")  # Second front within the window: on the line.
        replay.add("1100", 3)
        with self.assertRaisesRegex(AssertionError, "end of the replay"):
            replay.run()
        self.assertEqual(replay.commands[done - 1], PIVOT_LEFT)
        self.assertEqual(replay.commands[done], STRAIGHT)

    def test_corner_pivot_from_vehicle_logs(self):
        """17 Nov runs: a 1.8 s minimum turned 180 degrees; stopping on one front lost the line."""
        replay = Replay()
        replay.add("1100")
        replay.add("1111", 3)  # Start box marker.
        replay.fill_until(3000 // route.POLL_MS, "1100")
        corner = replay.add("0010", route.SIDE_CONFIRMATIONS)
        sweep_start = corner + ALIGN_TICKS + PAUSE_TICKS + route.PIVOT_MIN_MS // route.POLL_MS
        replay.fill_until(sweep_start, "0010")
        for pattern in ("0000", "0010", "0000"):
            replay.add(pattern, 3)
        flash = replay.add("1000", 2)  # The leading front sensor alone keeps turning.
        centred = replay.add("1100")
        replay.add("1100", 3)
        with self.assertRaisesRegex(AssertionError, "end of the replay"):
            replay.run()
        for tick in range(corner + ALIGN_TICKS + PAUSE_TICKS, centred):
            self.assertEqual(replay.commands[tick], PIVOT_LEFT)
        self.assertEqual(replay.commands[flash], PIVOT_LEFT)
        self.assertEqual(replay.commands[centred], STRAIGHT)
        self.assertIn("First corner pivot done: counting pickup branches", replay.messages)

    def test_lost_line_on_straight_arcs_back_toward_last_front_seen(self):
        """17 Nov run 2: 1000 then 0000 drove straight off the line to the right."""
        replay = Replay()
        replay.add("1100", 5)
        replay.add("1000")
        lost_left = replay.add("0000", 5)
        replay.add("1100", 5)
        replay.add("0100")
        lost_right = replay.add("0000", 5)
        replay.add("1100", 5)
        lost_centred = replay.add("0000", 3)  # No side known: drive straight.
        replay.add("1100", 2)
        with self.assertRaisesRegex(AssertionError, "end of the replay"):
            replay.run(start_on_return=True)
        c = replay.commands
        for tick in range(lost_left - 4, lost_left + 1):
            self.assertEqual(c[tick], (route.RECOVER_INNER_DUTY, route.RIGHT_FOLLOW_DUTY))
        for tick in range(lost_right - 4, lost_right + 1):
            self.assertEqual(c[tick], (route.FOLLOW_DUTY, route.RECOVER_INNER_DUTY))
        self.assertEqual(c[lost_centred], STRAIGHT)

    def test_bay_settings_set_branch_counts(self):
        saved = route.LOADING_BAY, route.DROPOFF_BAY
        try:
            for loading, dropoff, pickup_count, dropoff_count in (
                    (3, 2, 5, 3), (3, 1, 5, 4), (1, 2, 3, 1), (6, 1, 8, 7)):
                route.LOADING_BAY, route.DROPOFF_BAY = loading, dropoff
                self.assertEqual(route.pickup_branches(), pickup_count)
                self.assertEqual(route.dropoff_branches(), dropoff_count)
        finally:
            route.LOADING_BAY, route.DROPOFF_BAY = saved

    def test_complete_route_with_pivots_and_bay_exits(self):
        self.assertEqual((route.LOADING_BAY, route.DROPOFF_BAY), (3, 2))
        replay, corner, corner_done, bay_pivot, bay_done, line_end = replay_to_loading_line_end()

        # Loading bay exit: pause, back up, pivot left 180 degrees with no axle drive.
        back_start = line_end + PAUSE_TICKS
        turn_start = back_start + route.LOADING_REVERSE_MS // route.POLL_MS
        replay.fill_until(back_start + 10, "0000")
        replay.fill_until(turn_start + PAUSE_TICKS + 5, "1100")  # Fronts back on the bay line.
        replay.add("0000", 3)
        replay.add("1100", 2)  # A short dark flicker has not left the bay line.
        replay.fill_until(turn_start + (route.PIVOT_STOP_MS + route.PIVOT_MIN_MS) // route.POLL_MS + 5, "0000")
        replay.add("1001", 4)  # The neighbouring bay line...
        replay.add("0000", 15)
        neighbour = replay.add("1100", 3)  # ...touched again soon after: the same line.
        replay.add("0000", route.TURN_180_MERGE_MS // route.POLL_MS + 20)
        turn_done = replay.add("1100")  # After a long gap: its own bay line at 180 degrees.

        # Back down the bay line; both side sensors on the main line, then pivot right.
        replay.add("1100", 20)
        replay.add("1110", 2)  # 17 Nov run 6: met at an angle, the left side lights first.
        replay.add("0110")
        replay.add("0010", 2)
        replay.add("0000", 3)  # The fronts pass the main line first: no recovery arc.
        main_pivot = replay.add("0001")  # Right side within the window: main line.
        main_done = replay.pivot(main_pivot, "0000", "1100")

        # Three right branches (loading bays 2 and 1, then the nearer green bay).
        replay.add("1101", 4)  # The right sensor is still on the loading bay spur.
        for _ in range(2):
            replay.add("1100", 5)
            replay.add("1101", 3)
        replay.add("1100", 5)
        drop_pivot = replay.add("1101", route.MARKER_CONFIRMATIONS)
        replay.add("1100", 30)
        drop_aligned = replay.pivot(drop_pivot, "0000", "1111")

        # Forward, then the same reverse exit; the right side reaches the main line first.
        forward_end = drop_aligned + route.DROPOFF_FORWARD_MS // route.POLL_MS
        replay.fill_until(forward_end + PAUSE_TICKS + 1, "1100")
        drop_right_done = replay.add("1101", 3)
        drop_both_done = replay.add("1111", 3)
        replay.add("0011", 3)
        drop_exit = replay.pivot(drop_both_done, "0000", "1101")

        # Home: past the other dropoff spur, pivot right at the corner, stop at the start box.
        replay.add("1100", 10)
        replay.add("1101", 5)
        replay.add("1100", 10)
        home_corner = replay.add("0001", route.MARKER_CONFIRMATIONS)
        home_done = replay.pivot(home_corner, "0001", "1101")
        replay.add("1101", 4)
        replay.add("1100", 4)
        replay.add("1111", 3)  # Start box marker.
        replay.add("1101", 2)
        replay.add("1100")
        finish = replay.add("1101", 3)

        self.assertEqual(replay.run(), "Start area marker detected; stopped")
        self.assertEqual(replay.index, finish)
        c = replay.commands

        # Every turn drives the axle onto the line, pauses, then pivots until both fronts light.
        for start, done, pivot in ((corner, corner_done, PIVOT_LEFT),
                                   (bay_pivot, bay_done, PIVOT_LEFT),
                                   (main_pivot, main_done, PIVOT_RIGHT),
                                   (drop_pivot, drop_aligned, PIVOT_RIGHT),
                                   (drop_both_done, drop_exit, PIVOT_LEFT),
                                   (home_corner, home_done, PIVOT_RIGHT)):
            for tick in range(start, start + ALIGN_TICKS):
                self.assertEqual(c[tick], STRAIGHT, "axle drive at tick %d" % tick)
            for tick in range(start + ALIGN_TICKS, start + ALIGN_TICKS + PAUSE_TICKS):
                self.assertEqual(c[tick], STOP, "pause at tick %d" % tick)
            for tick in range(start + ALIGN_TICKS + PAUSE_TICKS, done):
                self.assertEqual(c[tick], pivot, "pivot at tick %d" % tick)
            self.assertEqual(c[done], STRAIGHT)
        self.assertEqual(c[replay.early_loss], (route.RECOVER_INNER_DUTY, route.RIGHT_FOLLOW_DUTY))

        # Back up from the loading bay line end, then the 180-degree pivot.
        for tick in range(line_end, back_start):
            self.assertEqual(c[tick], STOP)
        for tick in range(back_start, turn_start):
            self.assertEqual(c[tick], (BACK, BACK))
        for tick in range(turn_start, turn_start + PAUSE_TICKS):
            self.assertEqual(c[tick], STOP)
        for tick in range(turn_start + PAUSE_TICKS, turn_done):
            self.assertEqual(c[tick], PIVOT_LEFT)
        self.assertEqual(c[neighbour], PIVOT_LEFT)  # The neighbouring line does not end the turn.
        self.assertEqual(c[turn_done], STRAIGHT)
        for tick in range(main_pivot - 4, main_pivot):
            self.assertEqual(c[tick], STRAIGHT)

        # Forward in the dropoff bay, then reverse out.
        for tick in range(drop_aligned + 1, forward_end):
            self.assertEqual(c[tick], STRAIGHT)
        for tick in range(forward_end, forward_end + PAUSE_TICKS):
            self.assertEqual(c[tick], STOP)
        for tick in range(forward_end + PAUSE_TICKS, drop_right_done):
            self.assertEqual(c[tick], (BACK, BACK))
        for tick in range(drop_right_done, drop_both_done):
            self.assertEqual(c[tick], (BACK, 0))
        self.assertEqual(c[finish], STOP)

        events = [m for m in replay.messages
                  if not m.startswith(("FL/", "Front sensors", "Powered", "Start sensors", "Pivot "))]
        contacts = [m for m in replay.messages if m.startswith("Pivot LEFT: line contact")]
        self.assertTrue(any("1/2" in m for m in contacts))
        self.assertTrue(any("same line 1/2" in m for m in contacts))
        self.assertTrue(any("2/2" in m for m in contacts))
        self.assertEqual(events, [
            "Corner: pivoting LEFT",
            "First corner pivot done: counting pickup branches",
            "LEFT branch 1/5", "LEFT branch 2/5", "LEFT branch 3/5", "LEFT branch 4/5",
            "LEFT branch 5/5",
            "Pivoting LEFT into the bay",
            "Loading bay pivot done: driving to the line end",
            "Loading bay line ended: backing up",
            "Loading bay: backed up, turning 180 degrees",
            "Loading bay turn done: driving back to the main line",
            "Main line reached: pivoting RIGHT toward dropoff",
            "Main line pivot done: counting right branches to dropoff",
            "RIGHT branch 1/3", "RIGHT branch 2/3", "RIGHT branch 3/3",
            "Pivoting RIGHT into the bay",
            "Dropoff pivot done: driving forward",
            "Dropoff forward done: reversing to the main line",
            "Dropoff bay: side sensors on main line, pivoting left",
            "Dropoff exit done: driving to the home corner",
            "Corner: pivoting RIGHT",
            "Home corner pivot done: driving to start area",
        ])

        # The dropoff-and-return replay starting after the main line pivot matches.
        start = main_done + 1
        standalone = Replay()
        standalone.frames = replay.frames[start:]
        self.assertEqual(standalone.run(start_on_return=True), "Start area marker detected; stopped")
        self.assertEqual(standalone.index, finish - start)
        for tick in range(start, finish + 1):
            self.assertEqual(standalone.commands[tick - start], c[tick],
                             "Dropoff and return wheel commands differ at tick %d" % tick)

    def test_loading_exit_ignores_side_flashes_too_far_apart(self):
        replay, *_, line_end = replay_to_loading_line_end()
        turn_start = line_end + (route.PIVOT_STOP_MS + route.LOADING_REVERSE_MS) // route.POLL_MS
        replay.fill_until(turn_start + PAUSE_TICKS + 5, "1100")
        replay.fill_until(turn_start + (route.PIVOT_STOP_MS + route.PIVOT_MIN_MS) // route.POLL_MS + 5, "0000")
        replay.add("0100", 3)
        replay.add("0000", route.TURN_180_MERGE_MS // route.POLL_MS + 20)
        replay.add("1100", 5)
        replay.add("1110", 2)  # A lone left flash in the bay...
        replay.add("1100", route.MAIN_LINE_PAIR_WINDOW_MS // route.POLL_MS + 5)
        replay.add("1101")  # ...and a right flash too late are not the main line.
        replay.add("1100", 5)
        with self.assertRaisesRegex(AssertionError, "end of the replay"):
            replay.run()
        self.assertNotIn("Main line reached: pivoting RIGHT toward dropoff", replay.messages)

    def test_dropoff_reverse_times_out_if_one_side_never_lights(self):
        replay = Replay()
        replay.add("1100", 5)
        for _ in range(2):
            replay.add("1101", 3)
            replay.add("1100", 5)
        drop_pivot = replay.add("1101", route.MARKER_CONFIRMATIONS)
        drop_aligned = replay.pivot(drop_pivot, "0000", "1100")
        forward_end = drop_aligned + route.DROPOFF_FORWARD_MS // route.POLL_MS
        timeout = forward_end + (route.PIVOT_STOP_MS + route.REVERSE_TIMEOUT_MS) // route.POLL_MS
        replay.fill_until(forward_end + 1, "1100")
        replay.fill_until(timeout + 2, "0010")
        self.assertEqual(replay.run(start_on_return=True),
                         "Dropoff bay reverse timed out before both side sensors lit; stopped")
        self.assertEqual(replay.index, timeout)
        self.assertEqual(replay.commands[timeout - 1], (0, BACK))
        self.assertEqual(replay.commands[timeout], STOP)

    def test_loading_bay_turn_times_out_without_finding_the_line(self):
        replay, *_, line_end = replay_to_loading_line_end()
        turn_start = line_end + (route.PIVOT_STOP_MS + route.LOADING_REVERSE_MS) // route.POLL_MS
        timeout = turn_start + (route.PIVOT_STOP_MS + route.TURN_180_TIMEOUT_MS) // route.POLL_MS
        replay.fill_until(timeout + 2, "0000")
        self.assertEqual(replay.run(), "Pivot LEFT timed out without finding the line; stopped")
        self.assertEqual(replay.index, timeout)
        self.assertEqual(replay.commands[timeout - 1], PIVOT_LEFT)
        self.assertEqual(replay.commands[timeout], STOP)

    def test_front_sensors_lost_too_long_stops(self):
        replay = Replay()
        replay.add("1100", 10)
        lost = replay.add("0000")
        limit = lost + route.LINE_LOST_LIMIT_MS // route.POLL_MS
        replay.fill_until(limit + 2, "0000")
        self.assertEqual(replay.run(), "Front sensors off the line for too long; stopped")
        self.assertEqual(replay.index, limit)
        self.assertEqual(replay.commands[limit], STOP)


if __name__ == "__main__":
    unittest.main()
