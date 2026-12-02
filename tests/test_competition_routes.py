"""Additional route replays: synthetic sensors and commands, no hardware I/O."""

import unittest

from Competition import a_upper_test, b_lower_test, b_upper_test, route_common
from Competition import field_map
from test_competition import Rig

core = route_common.core
ENTRIES = (a_upper_test, b_lower_test, b_upper_test)


class RouteRig(Rig):
    def __init__(self, entry, test_pickup_bay=6, detector=None, wrapped=False):
        Rig.__init__(self, test_pickup_bay, detector, wrapped)
        self.controller = entry.CompetitionController(
            self, self, self, self.messages.append, test_pickup_bay, detector)

    def begin(self):
        c = self.controller
        c.start((1, 1, 1, 1))
        if c.upper:
            self.feed("1111", 5)
            self.feed("1100", 5)
            self.feed("1111", 3)  # Box edge, not row 1.
            self.feed("1100", 5)
            if c.stage != "COUNT_FIRST" or c.branch.count:
                raise AssertionError("Box edge was not excluded from upper rack count")
        else:
            self.feed("1111", 60 + route_common.lower.START_FORWARD_MS // core.POLL_MS)
            self.feed("0000", 20)
            self.feed("1100", 3)  # Mirrored AL startup accepts the front pair alone.
            self.feed("1100", 5)
            self.feed("1111", 5)
            self.feed("1100", 5)
            self.until(lambda: self.diff_ms(self.now, c.departure_started) >= core.START_SIDE_IGNORE_MS)
            self.feed("0010", core.SIDE_CONFIRMATIONS)
            self.pivot_to("COUNT_FIRST")

    def clear_b_lower_rack(self):
        c = self.controller
        if c.stage == "COUNT_LOADING" and c.rack == "B" and not c.upper:
            self.feed("1100", 2000 // core.POLL_MS + 1)

    def row(self, side):
        self.feed("1100", core.SIDE_CONFIRMATIONS)
        self.feed("1111" if self.controller.upper and self.controller.stage in (
            "COUNT_FIRST", "COUNT_NEXT", "COUNT_DOWN_ROWS") else (
                "1110" if side == "LEFT" else "1101"), core.SIDE_CONFIRMATIONS)

    def _exit_pivot(self):
        """Find the active pivot inside wrapped actions (extra turn, grip, mirror, exit)."""
        node, seen = self.controller.action, 0
        while node is not None and seen < 10:
            if hasattr(node, "line_number"):
                return node
            node = next((getattr(node, name) for name in ("pivot", "motion", "action", "then", "inner")
                         if getattr(node, name, None) is not None), None)
            seen += 1
        return None

    def exit_pivot_to(self, target):
        """pivot_to, feeding one extra line contact for each line the exit pivot skips."""
        pivot = self._exit_pivot()
        if hasattr(pivot, "spin_started"):
            self.until(lambda: self.controller.stage == target and self.controller.action is None,
                       "1100", limit=250)
            return
        lines = getattr(pivot, "line_number", 1)
        if lines <= 1:
            return self.pivot_to(target)
        self.feed("1100", (core.AXLE_ALIGN_MS + core.PIVOT_STOP_MS) // core.POLL_MS)
        self.feed("0000", (core.PIVOT_MIN_MS + core.PIVOT_DARK_MS) // core.POLL_MS + 2)
        for unused in range(lines - 1):
            self.feed("1100", 3)  # A line to skip (the adjacent line).
            self.feed("0000", (core.TURN_180_MERGE_MS + core.PIVOT_DARK_MS) // core.POLL_MS + 3)
        self.until(lambda: self.controller.stage == target and self.controller.action is None,
                   "1100", limit=80)

    def box_edge_stage(self):
        """First descent stage: the polarity route turns at the first crossing."""
        c = self.controller
        if hasattr(c, "hall_threshold"):
            from Competition import polarity_competition as pc
            if pc.DESCENT_TURN_AT_FIRST_CROSSING:
                return "TO_RAMP_BASE"
        return "TO_BOX_EDGE"

    def upper_a_exit(self, marker="1110"):
        c = self.controller
        self.until(lambda: "AU REVERSE" in c.action.label)
        self.feed(marker, core.MARKER_CONFIRMATIONS)
        if c.action is not None and "AU REVERSE" in c.action.label:
            self.feed("1111", core.MARKER_CONFIRMATIONS)  # Squared up on the centre line.
        self.until(lambda: "PIVOT LEFT" in c.action.label or "PIVOT RIGHT" in c.action.label)
        self.exit_pivot_to(self.box_edge_stage() if c.bay == 1 else "COUNT_DOWN_ROWS")

    def visit(self, bay, take=False):
        c = self.controller
        if bay == 1:
            for unused in range(1 if c.upper else 3):
                self.row(c.spur_side)
            self.pivot_to("SPUR_IN")
        elif c.stage != "SPUR_IN" or c.bay != bay:
            raise AssertionError("Direct connector did not reach the next bay")
        self.line_end()
        if not take and bay < 6:
            self.next_bay()
            return
        if c.upper and c.pickup_commanded and (
                c.profile["rack"] == "A" or hasattr(c, "hall_threshold")):
            # A upper, and the polarity B upper (mirrored), reverse to the centre line.
            self.upper_a_exit()
            return
        self.turnaround()
        if c.pickup_commanded:
            self.feed("1100")
        self.feed("1111")
        expected = (("COUNT_DOWN_ROWS" if bay > 1 else self.box_edge_stage()) if c.upper else "COUNT_LOADING")
        self.pivot_to(expected)

    def descend(self):
        c = self.controller
        for unused in range(c.bay - 1):
            self.row(route_common.opposite(c.spur_side))
        first = self.box_edge_stage()
        if c.stage != first:
            raise AssertionError("Did not clear the remaining upper rows")
        if c.bay > 1:
            self.feed("1100", route_common.BOX_EDGE_IGNORE_AFTER_ROW_MS // core.POLL_MS)
        if first == "TO_BOX_EDGE":
            self.feed("1100", 5)
            self.feed("1111", 3)  # Upper edge of the box, keep driving south.
            if c.stage != "BOX_RETURN_CLEAR" or c.action is not None:
                raise AssertionError("Turned too early at the upper edge of the box")
        self.feed("1100", 5)
        self.feed("1111", 3)  # Start baseline, turn to the outer aisle here.
        self.pivot_to("TO_OUTER_CORNER")
        if not getattr(c, "box_exit_seen", True):
            # Polarity route: cross the start box's side edge before the corner counts.
            self.feed("1100", core.SIDE_CONFIRMATIONS)
            self.feed("1111", 3)
            self.feed("1100", core.SIDE_CONFIRMATIONS)
            if not c.box_exit_seen:
                raise AssertionError("Start box edge not seen after the home pivot")
        if hasattr(c, "_corner_too_soon"):
            # Polarity route: side lines are ignored for 2 s after the pivot and a corner needs
            # 1.5 s with no side sensor on before it.
            self.feed("1100", 2100 // core.POLL_MS)
        self.feed("0001" if c.rack == "A" else "0010", core.SIDE_CONFIRMATIONS)
        self.pivot_to("COUNT_OUTER_LOADING")

    def loading_and_home(self):
        c = self.controller
        if c.upper:
            self.descend()
            target = field_map.first_branch(c.outer_aisle, c.destination)
            side = c.outer_inward
        else:
            self.clear_b_lower_rack()
            target = c._loading_branch_target()
            side = route_common.opposite(c.spur_side)
        for unused in range(target):
            self.row(side)
        self.pivot_to("LOADING_FORWARD")
        self.until(lambda: c.action is not None)
        self.until(lambda: "REVERSE" in c.action.label)
        self.feed("1100", 2)
        self.feed("0010", core.MARKER_CONFIRMATIONS + 1)
        expected = "PIVOT RIGHT" if c.rack == "A" else "PIVOT LEFT"
        if c.action.label != expected:
            raise AssertionError("The first side marker did not start the homeward pivot")
        self.pivot_to("TO_HOME_CORNER")
        self.feed("0010" if c.rack == "A" else "0001", core.SIDE_CONFIRMATIONS)
        self.pivot_to("TO_FINISH")
        self.feed("1100", core.MARKER_CONFIRMATIONS)
        self.feed("1111", core.MARKER_CONFIRMATIONS)
        return self.feed("1110" if c.rack == "A" else "1101", core.MARKER_CONFIRMATIONS)


class AdditionalRoutesTests(unittest.TestCase):
    def test_upper_departure_consumes_staggered_first_flashes_without_counting_a_row(self):
        for entry in (a_upper_test, b_upper_test):
            for first, second in (("1110", "1101"), ("1101", "1110")):
                rig = RouteRig(entry)
                rig.controller.start((1, 1, 1, 1))
                rig.feed("1100", core.SIDE_CONFIRMATIONS)
                rig.feed(first)
                rig.feed("1100", core.SIDE_CONFIRMATIONS + 10)
                self.assertEqual(rig.controller.stage, "BOX_EXIT_CROSS")
                rig.feed(second)
                self.assertEqual(rig.controller.stage, "BOX_EXIT_CLEAR")
                self.assertIsNone(rig.controller.action)
                rig.feed("1100", core.SIDE_CONFIRMATIONS)
                self.assertEqual(rig.controller.stage, "COUNT_FIRST")
                self.assertEqual(rig.controller.branch.count, 0)

    def test_all_three_complete_six_bays_grip_release_and_return(self):
        for entry in ENTRIES:
            with self.subTest(entry=entry.PROFILE["name"]):
                rig = RouteRig(entry)
                rig.begin()
                for bay in range(1, 7):
                    rig.visit(bay, take=bay == 6)
                self.assertIn("route test complete", rig.loading_and_home())
                self.assertEqual(rig.command, (0, 0))
                self.assertTrue(rig.controller.dropoff_commanded)
                self.assertEqual([e[1] for e in rig.servo], ["CLOSE", "UP", "DOWN", "OPEN"])
                self.assertEqual([e[2] for e in rig.servo], [6, 6, 6, 6])
                labels = [message.split(" | ")[1] for message in rig.messages
                          if message.startswith("STAGE SPUR_IN")]
                self.assertEqual(labels, list(rig.controller.slots))

    def test_all_three_complete_through_tick_wrap(self):
        for entry in ENTRIES:
            with self.subTest(entry=entry.PROFILE["name"]):
                rig = RouteRig(entry, wrapped=True)
                rig.begin()
                for bay in range(1, 7):
                    rig.visit(bay, take=bay == 6)
                self.assertIn("route test complete", rig.loading_and_home())

    def test_early_selection_at_each_bay_updates_remaining_rows_and_depot_counts(self):
        for entry in ENTRIES:
            for selected in range(1, 7):
                with self.subTest(entry=entry.PROFILE["name"], selected=selected):
                    inspected = []
                    target = "%s%d%s" % (entry.PROFILE["rack"], selected, entry.PROFILE["level"])

                    def detector(name):
                        inspected.append(name)
                        return name == target

                    rig = RouteRig(entry, detector=detector)
                    rig.begin()
                    for bay in range(1, selected + 1):
                        rig.visit(bay, take=bay == selected)
                    self.assertIn("route test complete", rig.loading_and_home())
                    self.assertEqual(inspected, list(rig.controller.slots[:selected]))
                    self.assertEqual([e[2] for e in rig.servo], [selected] * 4)

    def test_upper_box_edge_is_not_row_one_and_is_not_a_return_turn(self):
        for entry in (a_upper_test, b_upper_test):
            rig = RouteRig(entry)
            c = rig.controller
            c.start((1, 1, 1, 1))
            rig.feed("1111", 15)
            self.assertEqual(c.stage, "BOX_DEPART")
            rig.feed("1100", 5)
            rig.feed("1111", 20)
            self.assertEqual(c.stage, "BOX_EXIT_CLEAR")
            self.assertIsNone(c.action)
            rig.feed("1100", 5)
            self.assertEqual(c.stage, "COUNT_FIRST")
            rig.row(c.spur_side)
            self.assertIsNotNone(c.action)
            self.assertEqual(c.branch.count, 1)

    def test_return_box_edge_requires_clearance_before_base_turn(self):
        for entry in (a_upper_test, b_upper_test):
            rig = RouteRig(entry)
            rig.begin()
            # Put the controller at the known return pose to isolate marker logic.
            rig.controller._stage("TO_BOX_EDGE", rig.now)
            rig.feed("1100", 5)
            rig.feed("1111", 50)
            self.assertEqual(rig.controller.stage, "BOX_RETURN_CLEAR")
            self.assertIsNone(rig.controller.action)
            rig.feed("1100", 5)
            rig.feed("1111", 3)
            self.assertIsNotNone(rig.controller.action)
            self.assertEqual(rig.controller.action.side, rig.controller.outer_inward)

    def test_upper_rows_accept_both_sides_and_do_not_double_count(self):
        counter = route_common.BranchCounter(bilateral=True)
        for unused in range(5):
            counter.observe((1, 1, 0, 0), "LEFT")
        for unused in range(40):
            counter.observe((1, 1, 1, 1), "LEFT")
        self.assertEqual(counter.count, 1)
        for unused in range(5):
            counter.observe((1, 1, 0, 0), "LEFT")
        for unused in range(5):
            counter.observe((1, 1, 1, 1), "LEFT")
        self.assertEqual(counter.count, 2)

    def test_b_lower_count_and_directions_match_right_aisle(self):
        rig = RouteRig(b_lower_test)
        rig.begin()
        self.assertEqual(rig.controller.spur_side, "LEFT")
        for bay in range(1, 7):
            rig.visit(bay, take=bay == 6)
        self.assertEqual(rig.controller.stage, "COUNT_LOADING")
        self.assertIn("B6L exit: RIGHT towards Loading 3", rig.messages)
        self.assertIn("route test complete", rig.loading_and_home())
        counted = [m for m in rig.messages if m.endswith("COUNT_LOADING")]
        self.assertEqual(len(counted), 2)
        self.assertIn("Pivoting RIGHT into Loading 3", rig.messages)

    def test_lower_loading_count_does_not_accept_a_bilateral_marker(self):
        for entry in (a_upper_test, b_upper_test):
            rig = RouteRig(entry)
            rig.controller._stage("COUNT_OUTER_LOADING", rig.now)
            rig.feed("1100", 5)
            rig.feed("1111", 20)
            self.assertEqual(rig.controller.branch.count, 0)
            self.assertIsNone(rig.controller.action)

    def test_lower_b_start_has_mirrored_approach_and_front_only_right_pivot(self):
        rig = RouteRig(b_lower_test)
        rig.controller.start((1, 1, 1, 1))
        rig.feed("1111", route_common.lower.START_FORWARD_MS // core.POLL_MS - 1)
        self.assertEqual(rig.command, (core.FOLLOW_DUTY, core.RIGHT_FOLLOW_DUTY))
        rig.feed("1111", 61)
        self.assertEqual(rig.command, (core.PIVOT_DUTY, -core.PIVOT_DUTY))
        rig.feed("0000", 20)
        rig.feed("1000", 5)
        self.assertEqual(rig.controller.stage, "START_ALIGN")
        rig.feed("1100", 3)
        self.assertEqual(rig.controller.stage, "DEPART")

    def test_all_profiles_stop_when_pivot_never_reacquires_line(self):
        for entry in ENTRIES:
            rig = RouteRig(entry)
            rig.begin()
            for unused in range(1 if rig.controller.upper else 3):
                rig.row(rig.controller.spur_side)
            timeout = core.AXLE_ALIGN_MS + core.PIVOT_STOP_MS + core.PIVOT_TIMEOUT_MS
            rig.feed("0000", timeout // core.POLL_MS + 2)
            self.assertIn("timed out", rig.controller.terminal)
            self.assertEqual(rig.command, (0, 0))

    def test_correct_outer_loading_branch_for_each_upper_route(self):
        for entry, count, side, destination in (
                (a_upper_test, 1, "RIGHT", "Loading 2"),
                (b_upper_test, 2, "LEFT", "Loading 4")):
            rig = RouteRig(entry)
            rig.begin()
            for bay in range(1, 7):
                rig.visit(bay, take=bay == 6)
            rig.loading_and_home()
            rows = [m for m in rig.messages if m.endswith("COUNT_DOWN_ROWS")]
            branches = [m for m in rig.messages if m.endswith("COUNT_OUTER_LOADING")]
            self.assertEqual(len(rows), 5)
            self.assertEqual(len(branches), count)
            self.assertIn("Pivoting %s into %s" % (side, destination), rig.messages)

    def test_missing_box_edge_times_out_without_fabricating_ramp_arrival(self):
        rig = RouteRig(a_upper_test)
        rig.controller.start((1, 1, 1, 1))
        rig.feed("1100", 5)
        rig.feed("1100", a_upper_test.LEG_TIMEOUT_MS // core.POLL_MS + 1)
        self.assertIn("BOX_EXIT_CROSS stage timed out", rig.controller.terminal)
        self.assertEqual(rig.command, (0, 0))

    def test_invalid_sensor_and_uncertain_detector_stop_all_entries(self):
        for entry in ENTRIES:
            rig = RouteRig(entry)
            rig.controller.start((1, 1, 1, 1))
            self.assertIn("Invalid", rig.controller.step((1, 2, 0, 0)))
            self.assertEqual(rig.command, (0, 0))
            rig = RouteRig(entry, detector=lambda name: None)
            rig.begin()
            for unused in range(1 if rig.controller.upper else 3):
                rig.row(rig.controller.spur_side)
            rig.pivot_to("SPUR_IN")
            rig.line_end()
            self.assertIn("uncertain", rig.controller.terminal)
            self.assertEqual(rig.servo, [])

    def test_no_pickup_mode_visits_all_without_servo_actions(self):
        for entry in ENTRIES:
            rig = RouteRig(entry, test_pickup_bay=None)
            rig.begin()
            for bay in range(1, 7):
                rig.visit(bay)
            self.assertIn("route test complete", rig.loading_and_home())
            self.assertEqual(rig.servo, [])

    def test_stop_in_each_box_phase_latches_without_turning(self):
        for entry in (a_upper_test, b_upper_test):
            for stage in ("BOX_DEPART", "BOX_EXIT_CROSS", "BOX_EXIT_CLEAR", "TO_BOX_EDGE",
                          "BOX_RETURN_CLEAR", "TO_RAMP_BASE"):
                rig = RouteRig(entry)
                rig.controller.start((1, 1, 1, 1))
                rig.controller._stage(stage, rig.now)
                rig.controller.stop("Operator stop")
                rig.feed("1111", 30)
                rig.feed("1100", 30)
                self.assertEqual(rig.command, (0, 0))
                self.assertEqual(rig.controller.terminal, "Operator stop")

    def test_stop_and_servo_fault_during_close_cannot_start_reverse(self):
        for entry in ENTRIES:
            for fault in (False, True):
                rig = RouteRig(entry, test_pickup_bay=1)
                rig.begin()
                for unused in range(1 if rig.controller.upper else 3):
                    rig.row(rig.controller.spur_side)
                rig.pivot_to("SPUR_IN")
                rig.line_end()
                if fault:
                    rig.fail_on = "CLOSE"
                    with self.assertRaises(OSError):
                        rig.until(lambda: bool(rig.servo))
                else:
                    rig.until(lambda: bool(rig.servo))
                    rig.controller.stop("Operator stop")
                rig.feed("1100", 500)
                self.assertEqual(rig.command, (0, 0))

    def test_profiles_and_controllers_do_not_modify_each_others_settings(self):
        rigs = [RouteRig(entry) for entry in ENTRIES]
        self.assertEqual([r.controller.destination for r in rigs], ["Loading 2", "Loading 3", "Loading 4"])
        rigs[0].controller.profile["ramp_duty"] = 0.5
        self.assertEqual(rigs[2].controller.profile["ramp_duty"], 0.6)
        self.assertEqual(core.MAIN_FOLLOW_DUTY, 0.85)

    def test_map_records_box_edge_separately_from_home_and_ramp(self):
        self.assertIn("BOX_RAMP_EDGE", field_map.neighbours("HOME"))
        self.assertIn("RAMP_FOOT", field_map.neighbours("BOX_RAMP_EDGE"))
        self.assertNotIn("RAMP_FOOT", field_map.neighbours("HOME"))


if __name__ == "__main__":
    unittest.main()
