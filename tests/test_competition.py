"""Synthetic Competition route checks; these do not establish vehicle alignment."""

from pathlib import Path
import ast
import unittest
from unittest.mock import patch

from Competition import a_lower_test as route
from Competition import field_map

core = route.core
ROOT = Path(__file__).resolve().parents[1]


class Rig:
    PERIOD = 1 << 30

    def __init__(self, test_pickup_bay=6, detector=None, wrapped=False):
        self.now = self.PERIOD - 200 if wrapped else 0
        self.command = (0, 0)
        self.commands = []
        self.messages = []
        self.servo = []
        self.fail_on = None
        self.controller = route.CompetitionController(
            self, self, self, self.messages.append, test_pickup_bay, detector)

    def now_ms(self):
        return self.now

    def diff_ms(self, newer, older):
        return (newer - older + self.PERIOD // 2) % self.PERIOD - self.PERIOD // 2

    def write(self, left, right):
        if not (-1 <= left <= 1 and -1 <= right <= 1):
            raise AssertionError("Invalid motor duty")
        self.command = (left, right)
        self.commands.append((self.now, left, right))

    def stop(self):
        self.write(0, 0)

    def _servo(self, action):
        self.servo.append((self.now, action, self.controller.bay))
        if action == self.fail_on:
            raise OSError("Synthetic servo fault")

    def open(self):
        self._servo("OPEN")

    def close(self):
        self._servo("CLOSE")

    def tilt_down(self):
        self._servo("DOWN")

    def tilt_carry(self):
        self._servo("UP")

    def feed(self, bits, ticks=1):
        result = None
        for unused in range(ticks):
            self.now = (self.now + core.POLL_MS) % self.PERIOD
            result = self.controller.step(tuple(int(v) for v in bits))
        return result

    def until(self, predicate, bits="1100", limit=900):
        for unused in range(limit):
            if predicate():
                return
            self.feed(bits)
            if self.controller.terminal:
                raise AssertionError(self.controller.terminal)
        raise AssertionError("Synthetic sequence did not reach its expected stage")

    def begin(self):
        self.controller.start((1, 1, 1, 1))
        self.feed("1111", 60 + route.START_FORWARD_MS // core.POLL_MS)
        self.feed("0000", 20)
        self.feed("1100", core.MARKER_CONFIRMATIONS)
        if self.controller.stage != "DEPART":
            raise AssertionError("Initial left pivot did not align")
        self.feed("1100", 5)
        self.feed("1111", 5)
        self.feed("1100", 5)
        self.until(lambda: self.diff_ms(self.now, self.controller.departure_started)
                   >= core.START_SIDE_IGNORE_MS)
        self.feed("0001", core.SIDE_CONFIRMATIONS)
        self.pivot_to("COUNT_FIRST")

    def pivot_to(self, target):
        self.feed("1100", (core.AXLE_ALIGN_MS + core.PIVOT_STOP_MS) // core.POLL_MS)
        self.feed("0000", (core.PIVOT_MIN_MS + core.PIVOT_DARK_MS) // core.POLL_MS + 2)
        self.until(lambda: self.controller.stage == target and self.controller.action is None,
                   "1100", limit=50)

    def branch(self, side):
        self.feed("1100", core.SIDE_CONFIRMATIONS)
        self.feed("1101" if side == "RIGHT" else "1110", core.SIDE_CONFIRMATIONS)

    def line_end(self):
        self.follow_spur()
        self.feed("0000", core.MARKER_CONFIRMATIONS)

    def follow_spur(self):
        self.feed("1100", core.PICKUP_SPUR_MIN_MS // core.POLL_MS + 1)

    def turnaround(self):
        self.until(lambda: self.controller.action is not None
                   and "TURN 180" in self.controller.action.label)
        self.feed("0000", (core.PIVOT_STOP_MS + core.PIVOT_MIN_MS
                            + core.PIVOT_DARK_MS) // core.POLL_MS + 5)
        contacts = (self.controller._loaded_turn_contacts()
                    if self.controller.pickup_commanded and self.controller.reverse_drive is not None
                    else core.TURN_180_LINE)
        for unused in range(contacts - 1):
            self.feed("1100", 3)
            self.feed("0000", core.TURN_180_MERGE_MS // core.POLL_MS + 20)
        self.until(lambda: self.controller.stage == "SPUR_EXIT" and self.controller.action is None,
                   "1100", limit=10)

    def visit(self, bay, take=False):
        if bay == 1:
            for unused in range(field_map.first_branch("LEFT_LOWER", "A1L")):
                self.branch("RIGHT")
            self.pivot_to("SPUR_IN")
        elif self.controller.stage != "SPUR_IN" or self.controller.bay != bay:
            raise AssertionError("Direct connector did not reach the next bay")
        self.line_end()
        if not take and bay < 6:
            self.next_bay()
            return
        self.turnaround()
        self.return_to_main()

    def return_to_main(self):
        if self.controller.pickup_commanded:
            self.feed("1100")
        self.feed("1111")
        self.pivot_to("COUNT_LOADING")

    def next_bay(self):
        previous = self.controller.bay
        action = self.controller.action
        self.until(lambda: self.controller.action.phase == "FIRST_PIVOT")
        # Side flashes are irrelevant on the first quarter-turn.
        self.feed("0011", (core.PIVOT_STOP_MS + core.PIVOT_MIN_MS + core.PIVOT_DARK_MS)
                  // core.POLL_MS + 5)
        self.feed("1111", core.TURN_FRONT_PAIR_CONFIRMATIONS)
        if self.controller.action.phase != "ADVANCE":
            raise AssertionError("First bay-link turn did not accept the front pair")
        self.feed("1100", action.forward_ms // core.POLL_MS)
        if action.require_dark_advance:
            self.feed("0000", core.BAY_LINK_CONFIRMATIONS)
        self.feed("0011", (core.PIVOT_STOP_MS + core.PIVOT_MIN_MS + core.PIVOT_DARK_MS)
                  // core.POLL_MS + 5)
        self.feed("1111", core.TURN_FRONT_PAIR_CONFIRMATIONS)
        if self.controller.action is None and action.require_clear_exit:
            raise AssertionError("Second bay-link turn accepted side interference")
        if action.require_clear_exit:
            self.feed("1100", core.TURN_FRONT_PAIR_CONFIRMATIONS)
        if (self.controller.bay != previous + 1 or self.controller.stage != "SPUR_IN"
                or self.controller.action is not None):
            raise AssertionError("Next bay did not start after stable 1100")

    def loading_and_home(self):
        for unused in range(self.controller.bay):
            self.branch("LEFT")
        self.pivot_to("LOADING_FORWARD")
        self.until(lambda: self.controller.action is not None)
        self.until(lambda: "REVERSE" in self.controller.action.label)
        self.feed("1100", 2)
        self.feed("0010", core.MARKER_CONFIRMATIONS + 1)
        if self.controller.action.label != "PIVOT RIGHT":
            raise AssertionError("The first side marker did not start the right pivot")
        self.pivot_to("TO_HOME_CORNER")
        self.feed("0010", core.SIDE_CONFIRMATIONS)
        self.pivot_to("TO_FINISH")
        self.feed("1100", core.MARKER_CONFIRMATIONS)
        self.feed("1111", core.MARKER_CONFIRMATIONS)
        return self.feed("1110", core.MARKER_CONFIRMATIONS)


class FieldMapTests(unittest.TestCase):
    def test_map_has_every_station_and_is_connected(self):
        for rack in ("A", "B"):
            for level in ("L", "U"):
                for name in field_map.rack_slots(rack, level):
                    self.assertIn(name, field_map.NODES)
                    self.assertEqual(len(field_map.neighbours(name)), 1)
        self.assertEqual(field_map.MISSION_ORDER,
                         (("A", "L", "Loading 1"), ("A", "U", "Loading 2"),
                          ("B", "L", "Loading 3"), ("B", "U", "Loading 4")))
        reached = {"HOME"}
        pending = ["HOME"]
        while pending:
            for name in field_map.neighbours(pending.pop()):
                if name not in reached:
                    pending.append(name)
                    reached.add(name)
        self.assertEqual(reached, set(field_map.NODES))
        self.assertEqual(field_map.first_branch("LEFT_LOWER", "A1L"), 3)
        self.assertEqual(field_map.return_branches("LEFT_LOWER", "A6L", "Loading 1"), 6)

    def test_vehicle_tuned_definitions_are_preserved_after_entry_rename(self):
        original = ast.parse((ROOT / "gripper_test_1123/slow_line_drive_gripper.py").read_text(encoding="utf-8"))
        integrated = ast.parse((ROOT / "Competition/first_competition.py").read_text(encoding="utf-8"))
        current = {node.name: node for node in integrated.body
                   if isinstance(node, (ast.FunctionDef, ast.ClassDef))}
        updated_definitions = {"board_main", "_Pivot", "_Turnaround", "DifferentialDrive", "_GripThenMove", "run_slow_line"}
        for node in original.body:
            if isinstance(node, (ast.FunctionDef, ast.ClassDef)) and node.name not in updated_definitions:
                self.assertEqual(ast.dump(node), ast.dump(current[node.name]), node.name)


class CompetitionTests(unittest.TestCase):
    def test_both_wheel_trims_at_motor_output(self):
        from unittest.mock import Mock
        from Competition import first_competition as core
        for sign in (-1, 1):
            left, right = Mock(), Mock()
            drive = core.DifferentialDrive(left, right, sign, 1)
            for request, expected, expected_right in (
                ((0.60, 0.60), 0.61, 0.61), ((-0.60, -0.60), -0.61, -0.61),
                ((-0.55, 0.55), -0.60, 0.60), ((0.55, -0.55), 0.60, -0.60),
                ((-0.25, 0.70), -0.60, 0.60), ((0.25, -0.70), 0.60, -0.60),
                ((0.99, 1), 1, 1), ((-0.99, -1), -0.61, -0.61),
                ((0, 0.60), 0, 0.61), ((0.60, 0), 0.61, 0),
            ):
                drive.write(*request)
                self.assertAlmostEqual(left.write.call_args.args[0], sign * expected)
                self.assertAlmostEqual(right.write.call_args.args[0], expected_right)
                self.assertAlmostEqual(drive.wheel_duties[1], expected_right)
                self.assertAlmostEqual(drive.wheel_duties[0], expected)
            drive.stop()
            left.write.assert_called_with(0)
            right.write.assert_called_with(0)
            self.assertEqual(drive.wheel_duties, (0, 0))

    def test_reverse_wheel_duties_stay_equal_for_all_front_patterns(self):
        from unittest.mock import Mock
        from Competition import first_competition as core
        left, right = Mock(), Mock()
        drive = core.DifferentialDrive(left, right, 1, 1)
        pins = [Mock() for _ in range(4)]
        duties = (-0.61, -0.61)
        for bits in ("0110", "1001", "1100", "0000"):
            for pin, bit in zip(pins, bits):
                pin.value.return_value = int(bit)
            self.assertEqual(core.read_drive_pattern(pins, drive), tuple(map(int, bits)))
            drive.write(-0.60, -0.60)
            left.write.assert_called_with(duties[0])
            right.write.assert_called_with(duties[1])
            self.assertEqual(drive.wheel_duties, duties)
            drive.write(-0.55, 0.55)
            self.assertAlmostEqual(drive.wheel_duties[0], -0.60)
            self.assertAlmostEqual(drive.wheel_duties[1], 0.60)
            drive.stop()
            self.assertEqual(drive.wheel_duties, (0, 0))

    def test_serial_start_uses_180_degrees_with_an_older_cached_support_module(self):
        class BeforeHardware(Exception):
            pass

        def capture(open_deg, closed_deg):
            self.assertEqual((open_deg, closed_deg), (180, 195))
            raise BeforeHardware()

        with patch.object(core, "GRIPPER_OPEN_DEG", 175):
            with patch.object(core, "_valid_gripper_angles", side_effect=capture):
                with self.assertRaises(BeforeHardware):
                    route.board_main()

    def test_start_drives_forward_for_600ms_before_pivot_pause(self):
        rig = Rig()
        rig.controller.start((1, 1, 1, 1))
        rig.feed("1111", route.START_FORWARD_MS // core.POLL_MS - 1)
        self.assertEqual(rig.command, (core.FOLLOW_DUTY, core.RIGHT_FOLLOW_DUTY))
        self.assertIsNone(rig.controller.action.turn)
        rig.feed("1111")
        self.assertEqual(rig.now, 600)
        self.assertEqual(rig.command, (0, 0))
        self.assertEqual(rig.controller.action.turn.pivot.started, 600)
        rig.feed("0000", (core.PIVOT_STOP_MS + core.PIVOT_MIN_MS + core.PIVOT_DARK_MS)
                 // core.POLL_MS + 5)
        start = len(rig.commands)
        rig.feed("1100")
        rig.feed("1000")
        rig.feed("1100")
        self.assertEqual(rig.controller.stage, "START_ALIGN")
        self.assertEqual({command[1:] for command in rig.commands[start:]}, {(-0.55, 0.55)})
        rig.feed("1100")
        self.assertEqual(rig.controller.stage, "DEPART")

    def test_shared_pivot_keeps_turning_through_multiple_front_confirmations(self):
        rig = Rig()
        c = rig.controller
        c._stage("TO_FIRST_CORNER", rig.now)
        c._begin(core._Pivot("RIGHT", rig.now, axle_ms=0), "COUNT_FIRST")
        with patch.object(core, "PIVOT_CONFIRMATIONS", 3):
            rig.feed("0000", (core.PIVOT_STOP_MS + core.PIVOT_MIN_MS) // core.POLL_MS + 1)
            start = len(rig.commands)
            rig.feed("1100", 2)
            self.assertEqual(c.stage, "TO_FIRST_CORNER")
            self.assertEqual({command[1:] for command in rig.commands[start:]}, {(0.55, -0.55)})
            rig.feed("1100")
        self.assertEqual(c.stage, "COUNT_FIRST")

    def test_stop_during_start_forward_prevents_the_left_turn(self):
        rig = Rig()
        rig.controller.start((1, 1, 1, 1))
        rig.feed("1111", 5)
        rig.controller.stop("Operator stop")
        rig.feed("0000", 100)
        rig.feed("1100", 10)
        self.assertEqual(rig.command, (0, 0))
        self.assertEqual(rig.controller.stage, "STOPPED")

    def test_mirrored_actions_keep_source_timing_servo_calls_and_swap_only_wheels(self):
        factories = (
            lambda rig: core._Pivot("LEFT", 0),
            lambda rig: core._PivotPlus(core._Pivot("LEFT", 0), core.BAY_PIVOT_EXTRA_MS),
            lambda rig: core._Turnaround(0),
            lambda rig: core._BayExit("Dropoff", 0, pause_ms=core.DROPOFF_EXIT_PAUSE_MS),
            lambda rig: core._ForwardThen(core.PICKUP_END_FORWARD_MS,
                core._GripThenMove(rig, "CLOSE", core._Turnaround, 0), 0),
            lambda rig: core._GripThenMove(rig, "OPEN", lambda now:
                core._BayExit("Dropoff", now, pause_ms=core.DROPOFF_EXIT_PAUSE_MS), 0),
        )
        frames = ("1100", "1000", "0100", "0000", "0010", "0001", "0011", "1111")
        for factory in factories:
            with self.subTest(factory=factory):
                source, reflected = Rig(), Rig()
                original = factory(source)
                mirror = route._MirroredAction(factory(reflected))
                for tick in range(1400):
                    source.now = reflected.now = tick * core.POLL_MS
                    canonical = tuple(map(int, frames[(tick // 60) % len(frames)]))
                    expected = original.step(source, source, source.now, canonical, source.messages.append)
                    actual = mirror.step(reflected, reflected, reflected.now,
                                         route._swap_pattern(canonical), reflected.messages.append)
                    self.assertEqual(actual, None if expected is None else route._swap_words(expected))
                    self.assertEqual(reflected.command, source.command[::-1])
                    self.assertEqual(reflected.servo, source.servo)
                    if expected is not None:
                        break

    def test_pickup_waits_two_seconds_from_close_before_powered_reverse(self):
        rig = Rig(test_pickup_bay=1)
        rig.begin()
        for unused in range(3):
            rig.branch("RIGHT")
        rig.pivot_to("SPUR_IN")
        rig.line_end()
        rig.until(lambda: bool(rig.servo))
        closed_at = rig.servo[0][0]
        rig.feed("1100", 2000 // core.POLL_MS - 1)
        self.assertEqual(rig.command, (0, 0))
        rig.until(lambda: rig.command[0] < 0 and rig.command[1] < 0)
        self.assertEqual(rig.diff_ms(rig.now, closed_at), 2000)

    def test_complete_a1_to_a6_pickup_loading1_home(self):
        rig = Rig()
        rig.begin()
        for bay in range(1, 7):
            rig.visit(bay, take=bay == 6)
        result = rig.loading_and_home()
        self.assertIn("route test complete", result)
        self.assertEqual(rig.command, (0, 0))
        self.assertTrue(rig.controller.dropoff_commanded)
        self.assertEqual([action for now, action, bay in rig.servo], ["CLOSE", "UP", "DOWN", "OPEN"])
        self.assertEqual([bay for now, action, bay in rig.servo], [6, 6, 6, 6])
        self.assertEqual([message.split(" | ")[-1] for message in rig.messages
                          if message.startswith("STAGE SPUR_IN")], list(route.SLOTS))
        self.assertEqual(sum(message.startswith("RIGHT branch") for message in rig.messages), 3)
        self.assertEqual(sum(message.startswith("LEFT branch") for message in rig.messages), 6)
        self.assertEqual(sum(message.startswith("Direct bay link:") for message in rig.messages), 5)
        self.assertEqual(sum("Rack exit: RIGHT" in message for message in rig.messages), 0)
        self.assertIn("A6L exit: LEFT towards Loading 1", rig.messages)
        self.assertIn("Corner: pivoting RIGHT", rig.messages)
        self.assertIn("Corner: pivoting LEFT", rig.messages)
        self.assertFalse(any("verified" in message for message in rig.messages))

    def test_full_route_survives_clock_wraparound(self):
        rig = Rig(wrapped=True)
        rig.begin()
        for bay in range(1, 7):
            rig.visit(bay, take=bay == 6)
        self.assertIn("route test complete", rig.loading_and_home())

    def test_real_detector_pickup_skips_remaining_bays(self):
        inspected = []

        def detector(name):
            inspected.append(name)
            return name == "A2L"

        rig = Rig(detector=detector)
        rig.begin()
        rig.visit(1)
        rig.visit(2, take=True)
        self.assertEqual(inspected, ["A1L", "A2L"])
        self.assertIn("route test complete", rig.loading_and_home())
        self.assertEqual(sum(message.startswith("LEFT branch") for message in rig.messages), 2)

    def test_route_only_never_closes_or_releases_claw(self):
        rig = Rig(test_pickup_bay=None)
        rig.begin()
        for bay in range(1, 6):
            rig.visit(bay)
        start = len(rig.commands)
        rig.visit(6)
        first_pivot = next((left, right) for unused, left, right in rig.commands[start:]
                           if left * right < 0)
        self.assertEqual(first_pivot, (-0.55, 0.55))
        self.assertIn("route test complete", rig.loading_and_home())
        self.assertEqual(rig.servo, [])
        self.assertFalse(rig.controller.dropoff_commanded)

    def test_initial_alignment_accepts_front_pair_for_every_side_pattern(self):
        for pattern in ("1100", "1101", "1110", "1111"):
            with self.subTest(pattern=pattern):
                rig = Rig()
                rig.controller.start((1, 1, 1, 1))
                rig.feed(pattern, 60 + route.START_FORWARD_MS // core.POLL_MS)
                self.assertEqual(rig.controller.stage, "START_ALIGN")
                rig.feed("0000", 15)
                rig.feed(pattern, core.TURN_FRONT_PAIR_CONFIRMATIONS - 1)
                self.assertEqual(rig.controller.stage, "START_ALIGN")
                rig.feed(pattern)
                self.assertEqual(rig.controller.stage, "DEPART")
                self.assertEqual(rig.command, (core.FOLLOW_DUTY, core.RIGHT_FOLLOW_DUTY))

    def test_start_front_pair_flash_does_not_count_as_stable_alignment(self):
        rig = Rig()
        rig.controller.start((1, 1, 1, 1))
        rig.feed("0000", 60 + route.START_FORWARD_MS // core.POLL_MS)
        rig.feed("1100", core.TURN_FRONT_PAIR_CONFIRMATIONS - 1)
        rig.feed("1000")
        rig.feed("1100", core.TURN_FRONT_PAIR_CONFIRMATIONS - 1)
        self.assertEqual(rig.controller.stage, "START_ALIGN")
        rig.feed("1100")
        self.assertEqual(rig.controller.stage, "DEPART")

    def test_start_crossing_and_its_edges_never_start_a_corner(self):
        rig = Rig()
        rig.controller.start((1, 1, 1, 1))
        rig.feed("0000", 60 + route.START_FORWARD_MS // core.POLL_MS)
        rig.feed("1101", 3)
        rig.feed("1100", 5)
        rig.feed("1111", 5)
        rig.feed("0001", 8)
        self.assertEqual(rig.controller.stage, "DEPART")
        self.assertIsNone(rig.controller.action)
        rig.feed("1100", 3)
        rig.feed("0001", 6)  # Still inside the preserved three-second guard.
        self.assertIsNone(rig.controller.action)

    def test_start_crossing_needs_no_artificial_gap_after_initial_alignment(self):
        rig = Rig()
        rig.controller.start((1, 1, 1, 1))
        rig.feed("0000", 60 + route.START_FORWARD_MS // core.POLL_MS)
        rig.feed("1101", core.MARKER_CONFIRMATIONS)
        rig.feed("1111", core.MARKER_CONFIRMATIONS)
        rig.feed("1100", core.MARKER_CONFIRMATIONS)
        self.assertEqual(rig.controller.stage, "TO_FIRST_CORNER")
        self.assertIsNone(rig.controller.action)

    def test_first_side_flashes_are_box_exit_even_when_staggered_after_ignore_time(self):
        for first, second in (("0010", "0001"), ("0001", "0010"), ("0011", "0011")):
            with self.subTest(first=first, second=second):
                rig = Rig()
                rig.controller.start((1, 1, 1, 1))
                rig.feed("0000", 60 + route.START_FORWARD_MS // core.POLL_MS)
                rig.feed("1100", core.MARKER_CONFIRMATIONS)
                rig.feed("1100", core.START_SIDE_IGNORE_MS // core.POLL_MS + 1)
                rig.feed(first)
                self.assertEqual(rig.controller.stage, "DEPART")
                self.assertIsNone(rig.controller.action)
                if first != "0011":
                    rig.feed("1100", core.MARKER_CONFIRMATIONS + 10)
                    self.assertEqual(rig.controller.stage, "DEPART")
                    rig.feed(second)
                self.assertIsNone(rig.controller.action)
                rig.feed("1100", core.MARKER_CONFIRMATIONS)
                self.assertEqual(rig.controller.stage, "TO_FIRST_CORNER")
                rig.feed("0001", core.SIDE_CONFIRMATIONS)
                self.assertIsNotNone(rig.controller.action)

    def test_one_departure_side_cannot_arm_the_first_corner(self):
        rig = Rig()
        rig.controller.start((1, 1, 1, 1))
        rig.feed("0000", 60 + route.START_FORWARD_MS // core.POLL_MS)
        rig.feed("1100", core.MARKER_CONFIRMATIONS)
        rig.feed("1100", core.START_SIDE_IGNORE_MS // core.POLL_MS + 1)
        rig.feed("0001", core.SIDE_CONFIRMATIONS)
        rig.feed("1100", core.MARKER_CONFIRMATIONS + 10)
        rig.feed("0001", core.SIDE_CONFIRMATIONS)
        self.assertEqual(rig.controller.stage, "DEPART")
        self.assertIsNone(rig.controller.action)

    def test_branch_noise_and_wide_start_marker_do_not_count(self):
        counter = route._BranchCounter()
        for unused in range(5):
            counter.observe((1, 1, 0, 0), "RIGHT")
        for unused in range(10):
            counter.observe((1, 1, 1, 1), "RIGHT")
        for unused in range(4):
            counter.observe((1, 1, 0, 1), "RIGHT")
            counter.observe((1, 1, 0, 0), "RIGHT")
        self.assertEqual(counter.count, 0)
        for unused in range(5):
            counter.observe((1, 1, 0, 1), "RIGHT")
        for unused in range(20):
            counter.observe((1, 1, 0, 1), "RIGHT")
        self.assertEqual(counter.count, 1)

    def test_front_steering_uses_physical_sides_without_mirroring(self):
        rig = Rig()
        rig.begin()
        rig.feed("1000", 3)
        self.assertLess(rig.command[0], rig.command[1])
        rig.feed("0100", 6)
        self.assertGreater(rig.command[0], rig.command[1])
        self.assertIsNone(rig.controller.action)

    def test_unconfirmed_spur_line_loss_turns_to_recover_only_after_the_guard(self):
        rig = Rig()
        # Model a spur transition without confirmed front-pair alignment.
        rig.controller._stage("SPUR_IN", rig.now)
        self.assertFalse(rig.controller.spur_end_armed)
        rig.feed("1000")
        rig.feed("0000", 2000 // core.POLL_MS - 2)
        self.assertIsNone(rig.controller.action)
        self.assertEqual(rig.servo, [])
        self.assertEqual(rig.command, (0.65, 0.65))
        rig.feed("0000")
        self.assertEqual(rig.command, (-0.55, 0.55))
        self.assertIsNone(rig.controller.action)

    def test_uncertain_detector_stops_before_gripper_or_reverse(self):
        rig = Rig(detector=lambda name: None)
        rig.begin()
        for unused in range(3):
            rig.branch("RIGHT")
        rig.pivot_to("SPUR_IN")
        rig.line_end()
        self.assertIn("uncertain", rig.controller.terminal)
        self.assertEqual(rig.servo, [])
        self.assertEqual(rig.command, (0, 0))

    def test_missing_initial_line_times_out_and_latches_stop(self):
        rig = Rig()
        rig.controller.start((1, 1, 1, 1))
        rig.feed("0000", (route.START_FORWARD_MS + core.PIVOT_STOP_MS
                           + core.PIVOT_TIMEOUT_MS) // core.POLL_MS + 2)
        self.assertIn("timed out", rig.controller.terminal)
        self.assertEqual(rig.command, (0, 0))
        rig.feed("1101", 10)
        self.assertEqual(rig.command, (0, 0))

    def test_stage_without_expected_junction_times_out(self):
        rig = Rig()
        rig.begin()
        rig.feed("1100", route.LEG_TIMEOUT_MS // core.POLL_MS + 1)
        self.assertIn("stage timed out", rig.controller.terminal)
        self.assertEqual(rig.command, (0, 0))

    def test_prolonged_line_loss_stops(self):
        rig = Rig()
        rig.begin()
        rig.feed("0000", core.LINE_LOST_LIMIT_MS // core.POLL_MS + 2)
        self.assertIn("off the line", rig.controller.terminal)
        self.assertEqual(rig.command, (0, 0))

    def test_stop_during_pickup_wait_never_restarts_reverse(self):
        rig = Rig(test_pickup_bay=1)
        rig.begin()
        for unused in range(3):
            rig.branch("RIGHT")
        rig.pivot_to("SPUR_IN")
        rig.line_end()
        rig.until(lambda: bool(rig.servo))
        self.assertEqual(rig.command, (0, 0))
        rig.controller.stop("Operator stop")
        rig.feed("1100", 500)
        self.assertEqual(rig.command, (0, 0))
        self.assertEqual([event[1] for event in rig.servo], ["CLOSE"])

    def test_servo_fault_stops_before_reversing(self):
        rig = Rig(test_pickup_bay=1)
        rig.fail_on = "CLOSE"
        rig.begin()
        for unused in range(3):
            rig.branch("RIGHT")
        rig.pivot_to("SPUR_IN")
        rig.line_end()
        with self.assertRaisesRegex(OSError, "servo fault"):
            rig.until(lambda: bool(rig.servo))
        self.assertEqual(rig.command, (0, 0))
        self.assertIsNotNone(rig.controller.terminal)

    def test_wrong_start_and_invalid_live_reading_do_not_move(self):
        rig = Rig()
        self.assertIn("all four sensors", rig.controller.start((1, 1, 0, 0)))
        self.assertEqual(rig.command, (0, 0))
        rig = Rig()
        rig.controller.start((1, 1, 1, 1))
        self.assertIn("Invalid", rig.controller.step((1, 2, 0, 0)))
        self.assertEqual(rig.command, (0, 0))


if __name__ == "__main__":
    unittest.main()
