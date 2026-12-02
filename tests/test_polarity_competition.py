"""Polarity planning layer: Hall classification, destination choice, cross-side route."""

import types
import unittest

from Competition import field_map, polarity_competition as pc, route_common
from test_competition_routes import RouteRig
from test_competition import Rig
from test_first_competition import MissionRig

core = route_common.core


class FakeADC:
    def __init__(self, volts):
        self.volts = volts

    def read_u16(self):
        return int(self.volts * 65535 / pc.HALL_VREF)


class BayHall:
    """Reports a magnet only at one bay of the current controller."""

    def __init__(self, rig, bay, polarity):
        self.rig, self.bay, self.polarity = rig, bay, polarity
        self.baseline = 1.9

    def classify(self, threshold_v=None):
        if self.rig.controller.bay == self.bay:
            return self.polarity, 1.9 + (0.3 if self.polarity == "N" else -0.3)
        return None, 1.9


def polarity_rig(index, bay, polarity, free=None):
    rig = RouteRig.__new__(RouteRig)
    RouteRig.__init__(rig, pc.a_upper_test)  # Builds the fake clock/drive/servo.
    rig.messages.clear()
    rig.free = free if free is not None else {s: list(n) for s, n in pc.SIDE_LOADINGS.items()}
    route = pc.polarity_route(pc.ROUTE_BASES[index])
    rig.controller = route(rig, rig, rig, rig.messages.append,
                           hall=BayHall(rig, bay, polarity), free=rig.free)
    line_end = rig.line_end

    def line_end_then_hall():
        # The bay end now drives in, reads and backs up before the original decision.
        line_end()
        rig.until(lambda: not isinstance(rig.controller.action, pc._HallApproach), bits="0000")
    rig.line_end = line_end_then_hall
    return rig


def begin(rig):
    """RouteRig.begin, with the first-corner side taken from the route (A or B)."""
    c = rig.controller
    if c.upper:
        return rig.begin()
    c.start((1, 1, 1, 1))
    rig.feed("1111", 60 + route_common.lower.START_FORWARD_MS // core.POLL_MS)
    rig.feed("0000", 20)
    rig.feed("1100", 3)
    rig.feed("1100", 5)
    rig.feed("1111", 5)
    rig.feed("1100", 5)
    rig.until(lambda: rig.diff_ms(rig.now, c.departure_started) >= core.START_SIDE_IGNORE_MS)
    rig.feed("0010" if c.outer_inward == "LEFT" else "0001", core.SIDE_CONFIRMATIONS)
    rig.pivot_to("COUNT_FIRST")


def reach_dropoff_pivot(rig):
    """Replay the approach, release and reverse up to the exit turn."""
    c = rig.controller
    if c.upper:
        rig.descend()
    if c.stage == "COUNT_OUTER_LOADING":
        target, side = field_map.first_branch(c.outer_aisle, c.destination), c.outer_inward
    else:
        rig.clear_b_lower_rack()
        target, side = c._loading_branch_target(), route_common.opposite(c.spur_side)
    for unused in range(target):
        rig.row(side)
    rig.pivot_to("LOADING_FORWARD")
    rig.until(lambda: c.action is not None)
    rig.until(lambda: "REVERSE" in c.action.label)
    rig.feed("1100")  # Start reversing with both side sensors clear.
    rig.feed("0011", core.MARKER_CONFIRMATIONS)


def reach_finish_leg(rig):
    c = rig.controller
    reach_dropoff_pivot(rig)
    rig.pivot_to("TO_HOME_CORNER")
    rig.feed("1100", pc.CORNER_SIDE_QUIET_MS // core.POLL_MS + 2)  # Quiet before the corner.
    rig.feed("0010" if c.rack == "A" else "0001", core.SIDE_CONFIRMATIONS)
    rig.pivot_to("TO_FINISH")


def loading_and_home(rig):
    c = rig.controller
    if isinstance(rig, PolarityMissionRig) and rig.mission.round_index == 0 and c.delivery_side == "B":
        reach_dropoff_pivot(rig)
        rig.pivot_to("COUNT_FIRST")
        return None
    reach_finish_leg(rig)
    if isinstance(rig, PolarityMissionRig) and rig.mission.round_index == 0 and c.rack == "A":
        # From this left turn the full mission passes the box into the B aisle.
        for _ in range(3):
            rig.row("LEFT")
        rig.feed("1100", core.SIDE_CONFIRMATIONS)
        rig.until(lambda: rig.diff_ms(rig.now, c.departure_started) >= core.START_SIDE_IGNORE_MS)
        rig.feed("0010", core.SIDE_CONFIRMATIONS)
        rig.pivot_to("COUNT_FIRST")
        return None
    rig.feed("1100", core.MARKER_CONFIRMATIONS)
    rig.feed("1111", core.MARKER_CONFIRMATIONS)
    return rig.feed("1110" if c.rack == "A" else "1101", core.MARKER_CONFIRMATIONS)


def finish_from_outer_corner(rig):
    """Other-aisle loading, release and home, as the upper routes do it."""
    c = rig.controller
    if not c.upper:
        # Lower cross-over: the side sensors are ignored for the first 2 s on the bottom line.
        rig.feed("1100", max(0, pc.OUTER_CORNER_IGNORE_MS - rig.diff_ms(rig.now, c.stage_started)) // core.POLL_MS + 2)
    rig.feed("0001" if c.rack == "A" else "0010", core.SIDE_CONFIRMATIONS)
    rig.pivot_to("COUNT_OUTER_LOADING")
    return loading_and_home(rig)


class GreenLight:
    def __init__(self, green):
        self.green = green

    def is_green(self):
        return self.green


class FakeLeds:
    def __init__(self):
        self.carrying = None
        self.is_off = False

    def update(self, carrying):
        self.carrying, self.is_off = carrying, False

    def off(self):
        self.is_off = True


class FakePin:
    def __init__(self):
        self.level = None

    def value(self, level):
        self.level = level


class IndicatorTests(unittest.TestCase):
    def test_amber_flashes_red_north_green_south(self):
        clock = types.SimpleNamespace(now=0)
        clock.now_ms = lambda: clock.now
        red, green, amber = FakePin(), FakePin(), FakePin()
        leds = pc.Indicators(red, green, amber, clock)
        seen = set()
        for t in range(0, 2000, 100):
            clock.now = t
            leds.update(None)
            seen.add(amber.level)
        self.assertEqual(seen, {0, 1})
        self.assertEqual((red.level, green.level), (0, 0))
        leds.update("N")
        self.assertEqual((red.level, green.level), (1, 0))
        leds.update("S")
        self.assertEqual((red.level, green.level), (0, 1))
        leds.off()
        self.assertEqual((red.level, green.level, amber.level), (0, 0, 0))


class FakeIrPin:
    IRQ_FALLING = 2

    def irq(self, trigger, handler):
        self.handler = handler


class TrafficLightTests(unittest.TestCase):
    def test_green_while_ir_edges_keep_arriving(self):
        clock = types.SimpleNamespace(now=0)
        clock.now_ms = lambda: clock.now
        clock.diff_ms = lambda a, b: a - b
        pin = FakeIrPin()
        light = pc.TrafficLight(pin, clock)
        self.assertFalse(light.is_green())  # Red: no IR yet.
        pin.handler(pin)
        self.assertTrue(light.is_green())
        clock.now = 1000  # ~1 s green-light period: still green.
        self.assertTrue(light.is_green())
        pin.handler(pin)
        clock.now = 1000 + pc.IR_GREEN_HOLD_MS
        self.assertFalse(light.is_green())  # No IR for the hold time: red.

    def test_upper_round_waits_fixed_time_when_ir_is_off(self):
        self.addCleanup(setattr, pc, "USE_IR_TRAFFIC_LIGHT", pc.USE_IR_TRAFFIC_LIGHT)
        pc.USE_IR_TRAFFIC_LIGHT = False  # Fixed-wait fallback.
        rig = RouteRig(pc.a_upper_test)
        mission = pc.PolarityMission(rig, rig, rig, rig.messages.append,
                                     hall=pc.HallSensor(FakeADC(1.9)), light=GreenLight(True),
                                     leds=FakeLeds())
        mission.start((1, 1, 1, 1))
        mission.round_index = pc.UPPER_ROUND_INDEXES[0]
        mission._begin_round((1, 1, 1, 1), from_ramp=False)
        self.assertEqual(mission.state, "WAIT_GREEN")  # Even though the light reads green.
        waited = 0
        while mission.state == "WAIT_GREEN":
            rig.now += core.POLL_MS
            waited += core.POLL_MS
            mission.step((1, 1, 1, 1))
            if mission.state == "WAIT_GREEN":
                self.assertEqual(rig.command, (0, 0))
        self.assertEqual(waited, pc.RAMP_WAIT_MS)
        self.assertTrue(mission.current.upper)
        self.assertIn("Ramp wait over: going up the ramp", rig.messages)

    def test_upper_round_waits_for_green_then_starts(self):
        self.addCleanup(setattr, pc, "USE_IR_TRAFFIC_LIGHT", pc.USE_IR_TRAFFIC_LIGHT)
        pc.USE_IR_TRAFFIC_LIGHT = True
        rig = RouteRig(pc.a_upper_test)
        light = GreenLight(False)
        mission = pc.PolarityMission(rig, rig, rig, rig.messages.append,
                                     hall=pc.HallSensor(FakeADC(1.9)), light=light, leds=FakeLeds())
        mission.start((1, 1, 1, 1))
        mission.round_index = pc.UPPER_ROUND_INDEXES[0]  # A upper is next.
        mission._begin_round((1, 1, 1, 1), from_ramp=False)
        self.assertEqual(mission.state, "WAIT_GREEN")
        for unused in range(50):
            rig.now += core.POLL_MS
            self.assertIsNone(mission.step((1, 1, 1, 1)))
            self.assertEqual(mission.state, "WAIT_GREEN")
            self.assertEqual(rig.command, (0, 0))
        light.green = True
        rig.now += core.POLL_MS
        mission.step((1, 1, 1, 1))
        self.assertEqual(mission.state, "RUN_ROUND")
        self.assertTrue(mission.current.upper)
        self.assertIn("Green light: going up the ramp", rig.messages)

    def test_lower_round_does_not_wait(self):
        rig = RouteRig(pc.a_upper_test)
        mission = pc.PolarityMission(rig, rig, rig, rig.messages.append,
                                     hall=pc.HallSensor(FakeADC(1.9)), light=GreenLight(False), leds=FakeLeds())
        mission.start((1, 1, 1, 1))
        self.assertEqual(mission.state, "RUN_ROUND")  # Round 1 is A lower.


class GreenDepartureTests(unittest.TestCase):
    def start_upper_to_green(self, round_index, release_pattern):
        rig = RouteRig(pc.a_upper_test)
        light = GreenLight(False)
        mission = pc.PolarityMission(rig, rig, rig, rig.messages.append, hall=BayHall(rig, 1, "N"),
                                     light=light, leds=FakeLeds())
        mission.round_index = round_index
        mission._begin_round((1, 1, 0, 0), from_ramp=True)
        self.assertEqual(mission.state, "WAIT_GREEN")
        self.assertEqual(rig.command, (0, 0))
        light.green = True
        self.assertIsNone(mission.step(release_pattern))
        return rig, mission

    def test_lost_line_drives_both_forward_and_either_front_restores_tracking(self):
        for index in pc.UPPER_ROUND_INDEXES:
            for front in ((1, 0, 0, 0), (0, 1, 0, 0)):
                with self.subTest(index=index, front=front):
                    rig, mission = self.start_upper_to_green(index, (0, 0, 0, 0))
                    search = (core.FOLLOW_DUTY, core.RIGHT_FOLLOW_DUTY + 0.10)
                    self.assertEqual(rig.command, search)
                    mission.step(front)
                    self.assertNotEqual(rig.command, search)
                    self.assertIsNone(mission.current.green_loss_started)
                    rig.now += 800  # B vehicle log: another dropout after leaving green.
                    mission.step((0, 0, 1, 1))
                    rig.now += 2990
                    mission.step((0, 0, 0, 0))
                    self.assertEqual(rig.command, search)
                    mission.step(front)
                    self.assertIsNone(mission.current.green_loss_started)

    def test_loss_spanning_ramp_stage_change_still_times_out_and_stops(self):
        rig, mission = self.start_upper_to_green(3, (1, 1, 0, 0))
        rig.now += route_common.AU1_LOCK_MS - core.POLL_MS
        mission.step((0, 0, 0, 0))
        rig.now += core.POLL_MS
        mission.step((0, 0, 0, 0))
        self.assertEqual(mission.current.stage, "COUNT_FIRST")
        rig.now += core.LINE_LOST_LIMIT_MS - core.POLL_MS
        self.assertIn("front line not recovered", mission.step((0, 0, 0, 0)))
        self.assertEqual(rig.command, (0, 0))

    def test_b_normal_forward_trim_and_directional_steering(self):
        rig = polarity_rig(3, 1, "S")
        c = rig.controller
        for stage in ("AU1_LOCK", "COUNT_FIRST", "COUNT_DOWN_ROWS", "TO_HOME_CORNER"):
            c._stage(stage, rig.now)
            c._follow((1, 1, 0, 0), rig.now)
            self.assertAlmostEqual(rig.command[0] - rig.command[1], pc.A_LOWER_BAY_RIGHT_BIAS)
            self.assertLessEqual(max(rig.command), 1)
            for _ in range(8):
                c._follow((1, 0, 0, 0), rig.now)
            self.assertLess(rig.command[0], rig.command[1])


class ALowerBiasTests(unittest.TestCase):
    def test_a_lower_bay_entry_runs_left_wheel_faster(self):
        for index, bias in ((0, pc.A_LOWER_BAY_RIGHT_BIAS), (2, 0)):  # B lower: no bias (original).
            rig = polarity_rig(index, 6, "N")
            c = rig.controller
            begin(rig)
            for unused in range(3):
                rig.row(c.spur_side)
            rig.pivot_to("SPUR_IN")
            start = len(rig.commands)
            rig.feed("1100", 20)
            straight = [cmd[1:] for cmd in rig.commands[start:]]
            diffs = {round(l - r, 6) for l, r in straight}
            self.assertEqual(diffs, {bias})


class ALowerBayLinkTests(unittest.TestCase):
    def test_a_lower_and_b_upper_share_the_longer_bay_link_advance(self):
        for index, extra in ((0, 100), (1, 0), (2, 0), (3, 100)):
            rig = polarity_rig(index, 6, "N")
            action = rig.controller._bay_link("LEFT", rig.now)
            link = getattr(action, "link", action)
            base = pc.a_lower_test.AL_BAY_LINK_FORWARD_MS
            self.assertEqual(link.forward_ms, base + extra)


class LoadedUpperReverseTests(unittest.TestCase):
    def test_motor_output_during_reverse_and_each_side_stop(self):
        motor = types.SimpleNamespace(write=lambda value: None)
        for index, right_duty in ((1, 0.61), (3, 0.71)):
            for bits, one_wheel in (("0010", (0, -round(right_duty - 0.01, 2))),
                                    ("0001", (-0.60, 0))):
                with self.subTest(index=index, first_side=bits):
                    rig = polarity_rig(index, 1, "N")
                    begin(rig)
                    rig.row(rig.controller.spur_side)
                    rig.pivot_to("SPUR_IN")
                    rig.line_end()
                    rig.until(lambda: "AU REVERSE" in rig.controller.action.label)
                    drive = core.DifferentialDrive(motor, motor, 1, 1)
                    rig.controller.reverse_drive.drive = pc._RecordingDrive(drive)
                    rig.feed("0000")
                    self.assertEqual(drive.wheel_duties, (-0.61, -right_duty))
                    rig.feed(bits, core.MARKER_CONFIRMATIONS)
                    self.assertEqual(drive.wheel_duties, one_wheel)
                    rig.feed("0011", core.MARKER_CONFIRMATIONS)
                    self.assertEqual(drive.wheel_duties, (0, 0))


class LoadedUpperTimedTurnTests(unittest.TestCase):
    def spinning(self, index):
        rig = polarity_rig(index, 1, "N")
        begin(rig)
        rig.row(rig.controller.spur_side)
        rig.pivot_to("SPUR_IN")
        rig.line_end()
        rig.until(lambda: "AU REVERSE" in rig.controller.action.label)
        rig.feed("1111", core.MARKER_CONFIRMATIONS)
        rig.until(lambda: rig.command[0] * rig.command[1] < 0)
        self.assertEqual(rig.command[0] < 0, index == 1)
        return rig

    def test_loaded_turn_drives_forward_at_1650_for_any_front_pattern(self):
        for index in (1, 3):
            for pattern in ("0000", "1010", "0101", "1111"):
                with self.subTest(index=index, pattern=pattern):
                    rig = self.spinning(index)
                    spin = rig.command
                    rig.feed(pattern, 164)
                    self.assertEqual(rig.command, spin)
                    rig.feed(pattern)
                    self.assertIsNone(rig.controller.action)
                    self.assertEqual(rig.controller.stage, "COUNT_DOWN_ROWS")
                    self.assertGreater(min(rig.command), 0)

    def test_b_upper_loaded_exit_searches_continuously_until_over_30_seconds(self):
        rig = self.spinning(3)
        rig.feed("0000", 165)
        self.assertIsNone(rig.controller.action)
        self.assertEqual(rig.command, (core.FOLLOW_DUTY + 0.05, core.RIGHT_FOLLOW_DUTY))
        start = len(rig.commands) - 1
        rig.feed("0011", 3000)  # Side lights alone cannot stop or steer the search.
        self.assertIsNone(rig.controller.terminal)
        self.assertTrue(all(cmd[1:] == rig.command for cmd in rig.commands[start:]))
        self.assertIsNotNone(rig.feed("0000"))
        self.assertEqual(rig.command, (0, 0))

    def test_b_upper_loaded_exit_resumes_on_either_front_and_restarts_loss_timer(self):
        for front in ("1000", "0100"):
            with self.subTest(front=front):
                rig = self.spinning(3)
                rig.feed("1100", 165)  # Loss can also begin after the first forward command.
                rig.feed("0010", 2100)  # Stay within the rack while searching.
                search = rig.command
                rig.feed(front)
                self.assertNotEqual(rig.command, search)
                rig.feed("0010", 1400)
                self.assertEqual(rig.command, search)
                self.assertIsNone(rig.controller.terminal)
                rig.clear_upper_rack()
                rig.feed("1111")
                self.assertEqual(rig.controller.stage, "BOX_RETURN_CLEAR")
                self.assertFalse(rig.controller.b_upper_exit_departure)

    def test_loaded_exit_search_at_later_bay_ends_on_first_return_row(self):
        for index in (1, 3):
            rig = polarity_rig(index, 4, "N")
            c = rig.controller
            c._stage("SPUR_IN", rig.now)
            c.pickup_commanded = True
            c.bay = 4
            c._stage("COUNT_DOWN_ROWS", rig.now)
            rig.feed("0000")
            self.assertEqual(c.b_upper_exit_departure, index == 3)
            if index == 3:
                self.assertEqual(rig.command, (core.FOLLOW_DUTY + 0.05, core.RIGHT_FOLLOW_DUTY))
                rig.row("LEFT")
                rig.feed("1100")
                self.assertEqual(c.branch.count, 1)
                self.assertFalse(c.b_upper_exit_departure)

    def test_first_poll_after_deadline_drives_forward_without_a_line(self):
        for index in (1, 3):
            with self.subTest(index=index):
                rig = self.spinning(index)
                rig.feed("0010", 164)
                rig.now += 11  # The v46 vehicle run reached the decision at 1661 ms.
                rig.feed("0000")
                self.assertIsNone(rig.controller.action)
                self.assertGreater(min(rig.command), 0)
                self.assertIn("Upper loaded turn: timed spin complete, forward at 1661 ms", rig.messages)


class HallSensorTests(unittest.TestCase):
    def test_classifies_against_measured_baseline(self):
        adc = FakeADC(1.9)
        hall = pc.HallSensor(adc)
        self.assertAlmostEqual(hall.calibrate(), 1.9, places=3)
        for volts, expected in ((1.939, None), (1.861, None), (2.01, "N"), (1.79, "S"),
                                (2.5, "N"), (1.2, "S")):
            adc.volts = volts
            self.assertEqual(hall.classify()[0], expected, volts)

    def test_all_four_racks_use_the_same_40_mv_threshold(self):
        baseline = 2.036
        adc = FakeADC(baseline)
        hall = pc.HallSensor(adc)
        hall.calibrate()
        for index in range(4):
            with self.subTest(rack=index):
                threshold = polarity_rig(index, 1, "S").controller.hall_threshold()
                self.assertEqual(threshold, 0.040)
                for mv, expected in ((-43, "S"), (-41, "S"), (-39, None),
                                     (39, None), (41, "N"), (44, "N")):
                    adc.volts = baseline + mv / 1000
                    self.assertEqual(hall.classify(threshold)[0], expected, mv)
                    self.assertEqual(hall.classify()[0], expected, mv)

    def test_classify_requires_calibration(self):
        with self.assertRaises(ValueError):
            pc.HallSensor(FakeADC(1.9)).classify()


class IrGateTests(unittest.TestCase):
    def test_route_waits_fixed_time_when_ir_is_off(self):
        self.addCleanup(setattr, pc, "USE_IR_TRAFFIC_LIGHT", pc.USE_IR_TRAFFIC_LIGHT)
        pc.USE_IR_TRAFFIC_LIGHT = False  # Fixed-wait fallback.
        rig = RouteRig(pc.a_upper_test)
        free = {side: list(names) for side, names in pc.SIDE_LOADINGS.items()}
        Route = pc.ir_gated(pc.polarity_route(pc.ROUTE_BASES[1]))
        c = Route(rig, rig, rig, rig.messages.append, hall=pc.HallSensor(FakeADC(1.9)), free=free)
        rig.controller = c
        self.assertIsNone(c.start((1, 1, 1, 1)))
        waited = 0
        while c.ir_waiting:
            rig.now += core.POLL_MS
            waited += core.POLL_MS
            c.step((1, 1, 1, 1))
            if c.ir_waiting:
                self.assertEqual(rig.command, (0, 0))
        self.assertEqual(waited, pc.RAMP_WAIT_MS)
        self.assertNotEqual(c.stage, "READY")
        self.assertIn("Ramp wait over: going up the ramp", rig.messages)

    def test_route_waits_tilted_for_green_then_tilts_down_and_starts(self):
        self.addCleanup(setattr, pc, "USE_IR_TRAFFIC_LIGHT", pc.USE_IR_TRAFFIC_LIGHT)
        pc.USE_IR_TRAFFIC_LIGHT = True
        rig = RouteRig(pc.a_upper_test)
        light = GreenLight(False)
        tilts = []
        rig._tilt = tilts.append
        free = {side: list(names) for side, names in pc.SIDE_LOADINGS.items()}
        Route = pc.ir_gated(pc.polarity_route(pc.ROUTE_BASES[1]))
        c = Route(rig, rig, rig, rig.messages.append, hall=pc.HallSensor(FakeADC(1.9)),
                  free=free, light=light)
        rig.controller = c
        self.assertIsNone(c.start((1, 1, 1, 1)))
        self.assertEqual(tilts, [pc.IR_TILT_DEG])
        for unused in range(30):
            rig.now += core.POLL_MS
            self.assertIsNone(c.step((1, 1, 1, 1)))
            self.assertEqual(rig.command, (0, 0))
        self.assertEqual(c.stage, "READY")
        light.green = True
        rig.now += core.POLL_MS
        c.step((1, 1, 1, 1))
        self.assertIn("DOWN", [e[1] for e in rig.servo])
        self.assertNotEqual(c.stage, "READY")
        self.assertIn("Green light: going up the ramp", rig.messages)


class UpperExitLineTests(unittest.TestCase):
    def test_empty_upper_exit_pivot_skips_the_adjacent_line(self):
        exit_action = pc._UpperExit(0, loaded=False)
        exit_action.samples = core.MARKER_CONFIRMATIONS
        drive = types.SimpleNamespace(write=lambda l, r: None, stop=lambda: None)
        clock = types.SimpleNamespace(diff_ms=lambda a, b: a - b)
        exit_action.step(drive, clock, 0, (0, 0, 0, 0), lambda m: None)
        self.assertEqual(exit_action.pivot.line_number, pc.AU_EXIT_LINE)
        self.assertEqual(pc.AU_EXIT_LINE, 2)

    def test_a_upper_pickup_uses_the_loaded_exit(self):
        rig = polarity_rig(1, 1, "N")
        c = rig.controller
        c.stage, c.pickup_commanded = "SPUR_IN", True
        grip = core._GripThenMove(rig, "CLOSE", pc.common._UpperAExit, rig.now)
        c._begin(grip, "COUNT_DOWN_ROWS")
        self.assertIs(grip.motion_factory, pc._UpperExit)


class EmptyUpperRackTests(unittest.TestCase):
    def test_empty_upper_rack_uses_reverse_to_centre_exit_not_180(self):
        for index in (1, 3):
            rig = polarity_rig(index, None, "N")  # No magnet anywhere.
            c = rig.controller
            c.stage, c.bay = "SPUR_IN", 6
            c._reset(rig.now)
            c.hall_reading = (None, 1.9)
            c._decide_spur_end(rig.now, False)
            self.assertIsInstance(c.action, pc._ExtraTurn)
            self.assertEqual(c.next_stage, "COUNT_DOWN_ROWS")
            self.assertIn("Empty upper rack: reverse to the centre line, then turn to the ramp",
                          rig.messages)

    def test_empty_lower_rack_keeps_its_turnaround(self):
        rig = polarity_rig(0, None, "N")
        c = rig.controller
        c.stage, c.bay = "SPUR_IN", 6
        c._reset(rig.now)
        c.hall_reading = (None, 1.9)
        c._decide_spur_end(rig.now, False)
        self.assertNotIsInstance(c.action, pc._ExtraTurn)
        self.assertEqual(c.next_stage, "SPUR_EXIT")


class UpperBayBiasTests(unittest.TestCase):
    def test_upper_bay_entry_a_right_wheel_and_b_a_lower_trim(self):
        for index, bias in ((1, -pc.A_UPPER_BAY_LEFT_BIAS), (3, pc.A_LOWER_BAY_RIGHT_BIAS)):
            rig = polarity_rig(index, 6, "N")
            c = rig.controller
            c.stage = "SPUR_IN"
            c._reset(rig.now)
            start = len(rig.commands)
            for unused in range(5):
                rig.now += core.POLL_MS
                c._follow((1, 1, 0, 0), rig.now)
            diffs = {round(l - r, 6) for unused_t, l, r in rig.commands[start:]}
            self.assertEqual(diffs, {round(bias, 6)}, index)


class GripperAngleTests(unittest.TestCase):
    def test_mission_sets_close_angle_and_carry_tilt_10(self):
        self.addCleanup(setattr, core, "TILT_CARRY_DEG", core.TILT_CARRY_DEG)
        self.addCleanup(setattr, core, "TURN_180_TIMEOUT_MS", core.TURN_180_TIMEOUT_MS)
        rig = RouteRig(pc.a_upper_test)
        pc.PolarityMission(rig, rig, rig, rig.messages.append,
                           hall=pc.HallSensor(FakeADC(1.9)), light=GreenLight(True), leds=FakeLeds())
        self.assertEqual(rig.closed_deg, pc.POLARITY_GRIPPER_CLOSED_DEG)
        self.assertEqual(core.TILT_CARRY_DEG, 10)
        self.assertGreater(core.TILT_CARRY_DEG, 0)  # Less than fully up.
        self.assertLess(core.TILT_CARRY_DEG, core.TILT_DOWN_DEG)


class MaxSpeedModeTests(unittest.TestCase):
    def test_apply_max_speed_sets_every_drive_speed_to_full(self):
        names = ("FOLLOW_DUTY", "RIGHT_FOLLOW_DUTY", "MAIN_FOLLOW_DUTY", "PIVOT_DUTY",
                 "REVERSE_DUTY", "BAY_LINK_REVERSE_DUTY", "HOME_RESET_REVERSE_DUTY",
                 "PHYSICAL_PIVOT_DUTY", "STRAIGHT_REVERSE_DUTY")
        saved = {name: getattr(core, name) for name in names}
        saved_ramp = pc.POLARITY_RAMP_DUTY
        self.addCleanup(setattr, pc, "MAX_SPEED_MODE", pc.MAX_SPEED_MODE)
        pc.MAX_SPEED_MODE = True  # Off on the vehicle for now; test the mode itself.
        try:
            pc.apply_max_speed()
            for name in names:
                expected = (pc.MAX_MODE_PIVOT_DUTY if name in ("PIVOT_DUTY", "PHYSICAL_PIVOT_DUTY")
                            else 1.0)
                self.assertEqual(getattr(core, name), expected, name)
            self.assertEqual(pc.POLARITY_RAMP_DUTY, 1.0)
            rig = polarity_rig(1, 6, "N")  # Upper route accepts ramp duty 1.0 in max mode.
            self.assertEqual(rig.controller.profile["ramp_duty"], 1.0)
        finally:
            for name, value in saved.items():
                setattr(core, name, value)
            pc.POLARITY_RAMP_DUTY = saved_ramp

    def test_capped_drive_never_exceeds_full_power(self):
        seen = []
        drive = pc._BiasDrive(types.SimpleNamespace(write=lambda l, r: seen.append((l, r)),
                                                    stop=lambda: None), 0)
        drive.write(1.12, 0.88)
        drive.write(-1.3, 1.3)
        self.assertEqual(seen, [(1, 0.88), (-1, 1)])


class MainDutyTests(unittest.TestCase):
    def test_main_aisle_at_full_power_and_core_duty_restored(self):
        default = core.MAIN_FOLLOW_DUTY
        rig = polarity_rig(0, 6, "N")
        c = rig.controller
        begin(rig)
        rig.feed("1100", 5)
        self.assertEqual(c.stage, "COUNT_FIRST")
        self.assertEqual(rig.command, (pc.POLARITY_MAIN_DUTY,) * 2)
        rig.feed("0100", 5)  # Steering: capped at 1.0, inner wheel slows.
        self.assertLessEqual(max(rig.command), 1.0)
        self.assertLess(min(rig.command), 1.0)
        self.assertEqual(core.MAIN_FOLLOW_DUTY, default)


class DescentNoRecoveryTests(unittest.TestCase):
    def test_fronts_dark_on_descent_drive_straight_not_pivot(self):
        """26 Nov: fronts left the ramp line at the baseline; recovery spun in place."""
        rig = polarity_rig(1, 6, "N")
        c = rig.controller
        c.stage = "TO_RAMP_BASE"
        c._reset(rig.now)
        for unused in range(5):
            rig.now += core.POLL_MS
            c._follow((1, 0, 0, 0), rig.now)  # Last seen on the left.
        for unused in range(20):
            rig.now += core.POLL_MS
            c._follow((0, 0, 0, 0), rig.now)
            left, right = rig.command
            self.assertGreater(left, 0)
            self.assertGreater(right, 0)  # Both wheels forward: no recovery pivot.


class UpperDescentSteerTests(unittest.TestCase):
    def test_upper_rows_steer_harder_capped_and_core_restored(self):
        """26 Nov: on COUNT_DOWN_ROWS the 0.12 correction could not hold the line."""
        default = core.ONE_SIDE_STEER
        rig = polarity_rig(1, 6, "N")
        c = rig.controller
        c.stage = "COUNT_DOWN_ROWS"
        c._reset(rig.now)
        for unused in range(10):
            rig.now += core.POLL_MS
            c._follow((1, 0, 0, 0), rig.now)  # Line under the front-left only.
        left, right = rig.command
        self.assertAlmostEqual(right - left, 2 * pc.UPPER_DESCENT_STEER, places=6)
        self.assertLessEqual(max(left, right), 1.0)
        self.assertEqual(core.ONE_SIDE_STEER, default)


class DescentFromLogTests(unittest.TestCase):
    def test_rack_clear_gap_uses_either_side_and_accepts_crossing_at_deadline(self):
        for index in (1, 3):
            with self.subTest(index=index):
                rig = polarity_rig(index, 2, "S")
                c = rig.controller
                c._set_side("B")
                c.bay = 2
                rig.now = rig.PERIOD - 500
                c._stage("COUNT_DOWN_ROWS", rig.now)
                rig.row(route_common.opposite(c.spur_side))
                self.assertEqual(c.stage, "COUNT_DOWN_ROWS")
                for marker in ("1110", "1101"):
                    rig.feed("1100", 199)
                    rig.feed(marker)
                    self.assertEqual(c.stage, "COUNT_DOWN_ROWS")
                rig.feed("1100", 200)
                self.assertEqual(c.stage, "COUNT_DOWN_ROWS")
                rig.feed("1110")  # The gap is exactly 2 s at this first side reading.
                self.assertEqual(c.stage, "TO_BOX_EDGE")
                rig.feed("1101")
                self.assertEqual(c.stage, "BOX_RETURN_CLEAR")
                self.assertIsNone(c.action)
                rig.feed("1100", core.SIDE_CONFIRMATIONS)
                self.assertEqual(c.stage, "TO_RAMP_BASE")
                rig.feed("0011")
                self.assertIn("Home base cross reached: pivot LEFT to outer aisle", rig.messages)

    def test_b5u_replay_accepts_box_edge_after_three_detected_rows(self):
        rig = polarity_rig(3, 5, "S", free={"A": ["Loading 1"], "B": []})
        c = rig.controller
        c._set_side("A")
        c.bay = 5
        c._stage("COUNT_DOWN_ROWS", rig.now)
        for _ in range(3):
            rig.row("LEFT")
            rig.feed("1100", 60)
        rig.feed("1100", 724)  # About 7.84 s from the third row to the box edge.
        self.assertEqual(c.stage, "TO_BOX_EDGE")
        rig.feed("1011")
        self.assertEqual(c.stage, "BOX_RETURN_CLEAR")
        rig.feed("1100", 80)
        rig.feed("0000", 20)
        rig.feed("0001", 10)
        rig.feed("0011")
        self.assertEqual(c.next_stage, "TO_OUTER_CORNER")
        self.assertEqual(c.action.side, "RIGHT")
        self.assertIsNone(c.terminal)

    def test_first_bay_can_clear_the_rack_without_counting_any_rows(self):
        for index in (1, 3):
            with self.subTest(index=index):
                rig = polarity_rig(index, 1, "N")
                c = rig.controller
                c._stage("COUNT_DOWN_ROWS", rig.now)
                rig.feed("1100", 201)
                self.assertEqual(c.stage, "TO_BOX_EDGE")
                rig.feed("1111")
                self.assertEqual(c.stage, "BOX_RETURN_CLEAR")
                self.assertIsNone(c.action)

    def test_loss_timer_is_preserved_across_the_rack_gap(self):
        rig = polarity_rig(1, 1, "N")
        c = rig.controller
        c._stage("COUNT_DOWN_ROWS", rig.now)
        rig.feed("0000", 201)
        self.assertEqual(c.stage, "TO_BOX_EDGE")
        self.assertIn("Front sensors off", rig.feed("0000", 300))
        self.assertEqual(rig.command, (0, 0))

    def test_baseline_advances_500_ms_before_either_delivery_turn(self):
        for route, side in ((1, "B"), (3, "A")):
            with self.subTest(route=route, side=side):
                rig = polarity_rig(route, 4, "S" if side == "B" else "N")
                c = rig.controller
                c._set_side(side)
                c._stage("COUNT_DOWN_ROWS", rig.now)
                rig.clear_upper_rack()
                rig.feed("1111")
                rig.feed("1100", core.SIDE_CONFIRMATIONS)
                rig.feed("0011")  # Confirm the second crossing and start the pivot action.
                self.assertEqual(c.next_stage, "TO_OUTER_CORNER")
                rig.feed("0000", 490 // core.POLL_MS)
                self.assertGreater(min(rig.command), 0)
                rig.feed("0000")  # 500 ms
                self.assertEqual(rig.command, (0, 0))
                rig.feed("0000", 140 // core.POLL_MS)
                self.assertEqual(rig.command, (0, 0))
                rig.feed("0000")  # 650 ms
                left, right = rig.command
                self.assertLess(left * right, 0)
                self.assertEqual(left > 0, side == "A")


class BaselineLeftSearchTests(unittest.TestCase):
    def finish_baseline_turn(self, route, destination):
        rig = polarity_rig(route, 4, "S" if destination == "B" else "N")
        c = rig.controller
        c._set_side(destination)
        c._stage("COUNT_DOWN_ROWS", rig.now)
        rig.clear_upper_rack()
        rig.feed("1111")
        rig.feed("1100", core.SIDE_CONFIRMATIONS)
        rig.feed("0011")
        rig.feed("0000", 105)
        rig.feed("1100")
        self.assertEqual(c.stage, "TO_OUTER_CORNER")
        self.assertIsNone(c.action)
        return rig

    def test_either_upper_rack_searches_through_box_edge_and_takes_real_corner(self):
        for route, front in ((1, "1000"), (3, "0100")):
            with self.subTest(route=route):
                rig = self.finish_baseline_turn(route, "B")
                c = rig.controller
                rig.feed("0000", 1000)
                self.assertEqual(rig.command, (0.60, 0.70))
                rig.feed("0011", 3)
                self.assertTrue(c.box_exit_seen)
                self.assertEqual(rig.command, (0.60, 0.70))
                rig.feed(front)
                self.assertNotEqual(rig.command, (0.60, 0.70))
                self.assertIsNone(c.lost_since)
                rig.feed("0000", 2200)
                self.assertIsNone(c.terminal)
                self.assertEqual(rig.command, (0.60, 0.70))
                rig.feed("0010", core.SIDE_CONFIRMATIONS)
                self.assertIsNotNone(c.action)
                self.assertEqual(c.action.side, "LEFT")
                self.assertEqual(c.next_stage, "COUNT_OUTER_LOADING")
                rig.pivot_to("COUNT_OUTER_LOADING")
                self.assertIsNone(c.baseline_left_search_ms)

    def test_continuous_loss_gets_all_30_seconds_then_stops(self):
        rig = self.finish_baseline_turn(1, "B")
        rig.now += 49000
        rig.feed("0000")
        rig.feed("0000", 2999)
        self.assertIsNone(rig.controller.terminal)
        self.assertEqual(rig.command, (0.60, 0.70))
        self.assertIn("front line missing for 30 s", rig.feed("0000"))
        self.assertEqual(rig.command, (0, 0))

    def test_right_turn_keeps_the_original_lost_line_limit(self):
        rig = self.finish_baseline_turn(3, "A")
        rig.feed("0000")
        self.assertNotEqual(rig.command, (0.60, 0.70))
        self.assertIn("Front sensors off", rig.feed("0000", core.LINE_LOST_LIMIT_MS // core.POLL_MS))


class ExitBoxBeforeCornerTests(unittest.TestCase):
    def test_no_corner_turn_until_the_start_box_edge_is_crossed(self):
        rig = polarity_rig(1, 1, "N")
        c = rig.controller
        c._stage("TO_OUTER_CORNER", rig.now)
        self.assertFalse(c.box_exit_seen)
        rig.feed("0001", core.SIDE_CONFIRMATIONS + 3)  # Corner-like, still inside the box.
        self.assertIsNone(c.action)
        self.assertEqual(c.stage, "TO_OUTER_CORNER")
        rig.feed("1100", core.SIDE_CONFIRMATIONS)
        rig.feed("1111", 3)  # The box side edge.
        self.assertTrue(c.box_exit_seen)
        rig.feed("1100", 3)
        rig.feed("1100", pc.OUTER_CORNER_IGNORE_MS // core.POLL_MS)  # Past the ignore window, quiet.
        rig.feed("0001", core.SIDE_CONFIRMATIONS)  # The real corner (A side: right).
        self.assertIsNotNone(c.action)


class OuterCornerIgnoreTests(unittest.TestCase):
    def test_lower_cross_over_ignores_a_line_met_in_the_first_two_seconds(self):
        """30 Nov: a line 1.7 s after the pivot was taken for the corner (wrong bay)."""
        rig = polarity_rig(0, 1, "S")
        c = rig.controller
        c._stage("TO_OUTER_CORNER", rig.now)
        c.upper = False
        started = rig.now
        rig.feed("0001" if c.rack == "A" else "0010", 1700 // core.POLL_MS)  # Line at 1.7 s: not the corner.
        self.assertIsNone(c.action)
        self.assertEqual(c.stage, "TO_OUTER_CORNER")
        rig.feed("1100", max(pc.CORNER_SIDE_QUIET_MS, pc.OUTER_CORNER_IGNORE_MS
                              - rig.diff_ms(rig.now, started)) // core.POLL_MS + 2)
        rig.feed("0001" if c.rack == "A" else "0010", core.SIDE_CONFIRMATIONS)  # Now the corner counts.
        self.assertIsNotNone(c.action)


class TraceKeepTests(unittest.TestCase):
    def test_long_previous_trace_is_kept_and_short_one_is_not(self):
        import os
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            old = os.getcwd()
            os.chdir(folder)
            try:
                pc._save_route_trace(["x" * 100] * 80)  # Long run.
                pc._keep_previous_trace()
                pc._save_route_trace(["short"])         # Short second press.
                self.assertTrue(os.path.exists(pc.ROUTE_TRACE_PREVIOUS))
                self.assertGreater(os.path.getsize(pc.ROUTE_TRACE_PREVIOUS), pc.ROUTE_TRACE_KEEP_MIN_BYTES)
                pc._keep_previous_trace()
                pc._save_route_trace(["short again"])   # Does not replace prev with a short log.
                self.assertGreater(os.path.getsize(pc.ROUTE_TRACE_PREVIOUS), pc.ROUTE_TRACE_KEEP_MIN_BYTES)
                for number in range(5):  # Only the newest three long runs are kept.
                    pc._keep_previous_trace()
                    pc._save_route_trace(["run %d " % number + "x" * 100] * 80)
                pc._keep_previous_trace()
                pc._save_route_trace(["last"])
                for name in pc.ROUTE_TRACE_HISTORY:
                    self.assertTrue(os.path.exists(name), name)
                self.assertIn("run 4", open(pc.ROUTE_TRACE_PREVIOUS).read())
                self.assertIn("run 3", open("prev2_route.log").read())
                self.assertIn("run 2", open("prev3_route.log").read())
            finally:
                os.chdir(old)


class FinishMarkerOrderTests(unittest.TestCase):
    def finish_rig(self, rack_index=0):
        rig = polarity_rig(rack_index, 1, "N")
        c = rig.controller
        c._stage("TO_FINISH", rig.now)
        return rig, c

    def test_marker_then_crossing_completes_the_route_at_home(self):
        """30 Nov log: 1110 at 80.5 s, then 1011 at 81.3 s; it drove on 10 s to the far corner."""
        rig, c = self.finish_rig()
        rig.feed("1100", 20)
        rig.feed("1110", core.MARKER_CONFIRMATIONS + 1)  # Single-side marker first.
        rig.feed("1100", 6)
        self.assertIsNone(c.terminal)
        rig.feed("1011", core.SIDE_CONFIRMATIONS + 1)    # Then the both-sides crossing.
        self.assertTrue(c.route_complete)
        self.assertIn("route test complete", c.terminal)

    def test_crossing_then_marker_still_works(self):
        rig, c = self.finish_rig()
        rig.feed("1100", 20)
        rig.feed("1011", core.SIDE_CONFIRMATIONS + 1)
        self.assertIsNone(c.terminal)
        rig.feed("1110", core.MARKER_CONFIRMATIONS + 1)
        self.assertTrue(c.route_complete)

    def test_a_crossing_with_no_recent_marker_does_not_complete(self):
        rig, c = self.finish_rig()
        rig.feed("1100", 20)
        rig.feed("1011", core.SIDE_CONFIRMATIONS + 1)
        self.assertIsNone(c.terminal)
        self.assertFalse(c.route_complete)

    def test_marker_too_long_before_the_crossing_does_not_count(self):
        rig, c = self.finish_rig()
        rig.feed("1110", core.MARKER_CONFIRMATIONS + 1)
        rig.feed("1100", pc.FINISH_MARKER_WINDOW_MS // core.POLL_MS + 20)
        rig.feed("1011", core.SIDE_CONFIRMATIONS + 1)
        self.assertFalse(c.route_complete)

    def test_the_home_leg_stops_instead_of_crossing_the_field(self):
        rig, c = self.finish_rig()
        result = rig.feed("1100", pc.FINISH_LEG_MAX_MS // core.POLL_MS + 5)
        self.assertIn("Home marker not found", c.terminal)
        self.assertEqual(rig.command, (0, 0))


class HomeResetTimingTests(unittest.TestCase):
    def test_a_slow_trace_save_does_not_use_up_the_home_pivot_axle_drive(self):
        """30 Nov: the end-of-round save took 0.7 s before the reset timers started."""
        rig = PolarityMissionRig("SNNS")
        # Exercise the real B-lower to A-upper reset.
        rig.start_a_cross_side_return()
        finish_from_outer_corner(rig)
        rig.begin_current()
        rig.visit_first_pickup("TO_CROSS_CORNER")
        saved = pc.TRACE_FLUSH
        try:
            def slow_save():
                rig.now += 700  # The save blocks the loop for 0.7 s.

            pc.TRACE_FLUSH = slow_save
            rig.feed("1100", pc.CORNER_SIDE_QUIET_MS // core.POLL_MS + 2)
            rig.feed("0001", core.SIDE_CONFIRMATIONS)
            rig.pivot_to("TO_OUTER_CORNER")
            self.assertIsNone(finish_from_outer_corner(rig))
        finally:
            pc.TRACE_FLUSH = saved
        self.assertEqual(rig.mission.state, "RESET_HOME")
        rig.feed("1101", 5)
        self.assertGreater(min(rig.command), 0)  # Still driving forward on the axle drive.


class HomeResetCentringTests(unittest.TestCase):
    def test_home_pivot_keeps_turning_after_the_line_and_next_round_starts_from_a_side_pose(self):
        reset = pc._HomeResetOneSide("RIGHT", 0, reverse_to_start=True)
        self.assertEqual(reset.pivot.side, "RIGHT")
        self.assertEqual(reset.pivot.extra_ms, pc.HOME_RESET_EXTRA_TURN_MS)

    def test_ramp_heading_advances_500_ms_then_pauses_before_pivot(self):
        for side in ("LEFT", "RIGHT"):
            rig = Rig()
            reset = pc._HomeResetOneSide(side, 0, reverse_to_start=False)
            for now in (400, 499):
                reset.step(rig, rig, now, (1, 1, 0, 0), rig.messages.append)
                self.assertGreater(min(rig.command), 0)
            for now in (500, 649):
                reset.step(rig, rig, now, (1, 1, 0, 0), rig.messages.append)
                self.assertEqual(rig.command, (0, 0))
            reset.step(rig, rig, 650, (0, 0, 0, 0), rig.messages.append)
            self.assertLess(rig.command[0] * rig.command[1], 0)
        normal = pc._HomeResetOneSide("LEFT", 0, reverse_to_start=True)
        self.assertEqual(normal.pivot.pivot.axle_ms, core.HOME_RESET_AXLE_MS + pc.HOME_RESET_AXLE_EXTRA_MS)

    def test_pose_with_one_side_sensor_is_accepted_and_starts_the_next_round(self):
        rig = PolarityMissionRig("SNNS")
        # Test the reverse-to-start controller independently of the direct B-aisle entry.
        rig.controller.rack = "B"
        rig.controller.route_complete = True
        rig.controller.stop("Synthetic route completion for home-reset test")
        rig.feed("1100")
        rig.feed("1100", ((core.HOME_RESET_AXLE_MS + pc.HOME_RESET_AXLE_EXTRA_MS) + core.PIVOT_STOP_MS) // core.POLL_MS)
        rig.feed("0000", (core.PIVOT_MIN_MS + core.PIVOT_DARK_MS) // core.POLL_MS + 2)
        rig.until(lambda: rig.mission.reset.started is not None)
        rig.feed("1010", core.HOME_RESET_CONFIRMATIONS + 1)  # One side sensor, not 1111.
        self.assertEqual(rig.mission.state, "RESET_HOME")  # Now driving forward to the line.
        rig.feed("1100", pc.HOME_RESET_FRONT_SAMPLES + 1)  # Fronts on the line: square.
        self.assertEqual(rig.mission.state, "PREPARE_NEXT")
        rig.feed("1010", core.GRIPPER_WAIT_MS // core.POLL_MS + 5)  # Pose stays a side pose.
        self.assertIsNone(rig.mission.terminal)
        self.assertEqual(rig.mission.round_index, 1)


class HomeResetOneSideTests(unittest.TestCase):
    class Clock:
        def __init__(self):
            self.t = 0

        def diff_ms(self, a, b):
            return a - b

    def run_reverse(self, patterns):
        """Pivot straight to DONE, then reverse over the patterns; returns (result, commands)."""
        commands = []

        class Drive:
            def write(self, left, right):
                commands.append((left, right))

            def stop(self):
                commands.append((0, 0))

        reset = pc._HomeResetOneSide("LEFT", 0, reverse_to_start=True)
        reset.pivot.step = lambda *args: "DONE"
        reset.step(Drive(), self.Clock(), 0, (0, 0, 0, 0), print)  # Pivot done, reverse starts.
        result = None
        for number, pattern in enumerate(patterns, 1):
            result = reset.step(Drive(), self.Clock(), number * 10, pattern, print)
            if result is not None:
                break
        return result, commands

    def test_one_side_sensor_confirmed_three_times_stops_the_reverse_then_drives_forward(self):
        result, commands = self.run_reverse([(0, 0, 0, 0), (0, 0, 1, 0), (0, 0, 1, 0), (0, 0, 0, 1)])
        self.assertIsNone(result)  # Reverse done; now forward to the line.
        self.assertEqual(commands[-1], (0, 0))  # Reverse stopped.

    def test_forward_phase_stops_when_both_fronts_are_on_the_line(self):
        sides = [(0, 0, 1, 0)] * 3
        result, commands = self.run_reverse(sides + [(0, 0, 0, 0), (0, 0, 0, 0), (1, 1, 0, 0), (1, 1, 0, 0)])
        self.assertEqual(result, "DONE")
        forward = [c for c in commands if c[0] > 0]
        self.assertTrue(forward and all(c[0] == c[1] for c in forward))
        self.assertEqual(commands[-1], (0, 0))

    def test_forward_phase_gives_up_after_its_time_limit(self):
        sides = [(0, 0, 1, 0)] * 3
        result, commands = self.run_reverse(sides + [(0, 0, 0, 0)] * (pc.HOME_RESET_FORWARD_MAX_MS // 10 + 3))
        self.assertEqual(result, "DONE")  # Never saw the front pair: stops anyway.
        self.assertEqual(commands[-1], (0, 0))

    def test_one_front_sensor_is_enough_to_stop_the_forward_phase(self):
        sides = [(0, 0, 1, 0)] * 3
        result, commands = self.run_reverse(sides + [(0, 0, 0, 0), (1, 0, 0, 0), (1, 0, 0, 0)])
        self.assertEqual(result, "DONE")

    def test_a_single_front_sample_is_not_enough(self):
        sides = [(0, 0, 1, 0)] * 3
        result, commands = self.run_reverse(sides + [(1, 1, 0, 0), (0, 0, 0, 0), (1, 1, 0, 0)])
        self.assertIsNone(result)

    def test_a_single_flicker_does_not_stop_the_reverse(self):
        result, commands = self.run_reverse([(0, 0, 1, 0), (0, 0, 0, 0), (0, 0, 1, 0), (0, 0, 0, 0)])
        self.assertIsNone(result)
        self.assertLess(commands[-1][0], 0)

    def test_front_sensors_alone_do_not_stop_the_reverse(self):
        result, commands = self.run_reverse([(1, 1, 0, 0)] * 6)
        self.assertIsNone(result)


class RingBufferTests(unittest.TestCase):
    def test_ring_keeps_the_newest_entries_in_order_and_never_grows(self):
        ring = pc._Ring(4)
        buffer_id = id(ring.buf)
        for number in range(10):
            ring.append(number)
        self.assertEqual(len(ring), 4)
        self.assertEqual([ring[i] for i in range(4)], [6, 7, 8, 9])
        self.assertEqual(ring[-1], 9)
        self.assertEqual(id(ring.buf), buffer_id)
        self.assertEqual(len(ring.buf), 4)
        with self.assertRaises(IndexError):
            ring[4]
        ring.clear()
        self.assertEqual(len(ring), 0)
        ring.append("a")
        self.assertEqual(ring[0], "a")

    def test_merge_accepts_rings(self):
        events, samples = pc._Ring(3), pc._Ring(3)
        for item in ((5, "a"), (9, "c")):
            events.append(item)
        for item in ((4, "4 ms | s"), (9, "9 ms | t"), (12, "12 ms | u"), (15, "15 ms | v")):
            samples.append(item)  # The oldest (4) is overwritten.
        self.assertEqual(pc._merge_trace(events, samples),
                         ["5 ms | # a", "9 ms | # c", "9 ms | t", "12 ms | u", "15 ms | v"])


class TraceSaveSafetyTests(unittest.TestCase):
    def test_a_failing_trace_generator_does_not_raise_and_notes_the_failure(self):
        import os
        import tempfile

        def broken():
            yield "first line"
            raise MemoryError("no heap")

        with tempfile.TemporaryDirectory() as folder:
            old = os.getcwd()
            os.chdir(folder)
            try:
                pc._save_route_trace(broken())  # Must not raise.
                text = open(pc.ROUTE_TRACE_FILE).read()
                self.assertIn("first line", text)
                self.assertIn("Route trace incomplete", text)
            finally:
                os.chdir(old)

    def test_merge_generator_matches_the_list_form(self):
        events = [(5, "a"), (9, "c")]
        samples = [(4, "4 ms | s"), (9, "9 ms | t"), (12, "12 ms | u")]
        self.assertEqual(list(pc._merge_trace_lines(events, samples)), pc._merge_trace(events, samples))
        self.assertEqual(pc._merge_trace(events, samples),
                         ["4 ms | s", "5 ms | # a", "9 ms | # c", "9 ms | t", "12 ms | u"])


class TraceFlushTests(unittest.TestCase):
    def test_flush_calls_the_saver_and_never_raises(self):
        calls = []
        saved = pc.TRACE_FLUSH
        try:
            pc.TRACE_FLUSH = lambda: calls.append(1)
            pc.flush_trace()
            self.assertEqual(calls, [1])

            def broken():
                raise OSError("flash full")

            pc.TRACE_FLUSH = broken
            pc.flush_trace()  # Must not stop the run.
            pc.TRACE_FLUSH = None
            pc.flush_trace()
        finally:
            pc.TRACE_FLUSH = saved


class HomeLegRecoveryTests(unittest.TestCase):
    def test_line_lost_just_after_the_dropoff_exit_is_recovered(self):
        rig = polarity_rig(0, 1, "S")
        c = rig.controller
        c._stage("TO_HOME_CORNER", rig.now)
        rig.feed("1000", 5)  # Line to the left, only FL on it.
        rig.feed("0000", 5)
        self.assertEqual(rig.command, (-core.PIVOT_DUTY, core.PIVOT_DUTY))  # Pivot back towards the left.
        rig.feed("0000", pc.HOME_LEG_RECOVERY_MS // core.POLL_MS)
        self.assertGreater(min(rig.command), 0)  # Later: the corner approach, drive on.

    def test_lost_line_late_in_the_leg_still_drives_straight(self):
        rig = polarity_rig(0, 1, "S")
        c = rig.controller
        c._stage("TO_HOME_CORNER", rig.now)
        rig.feed("1000", 5)
        rig.feed("1100", pc.HOME_LEG_RECOVERY_MS // core.POLL_MS)
        rig.feed("0000", 5)  # The corner: fronts dark.
        self.assertGreater(min(rig.command), 0)


class UpperStartMirrorTests(unittest.TestCase):
    def test_both_upper_racks_start_from_the_ramp_heading_and_lock_the_side_lines(self):
        for index, side in ((1, "LEFT"), (3, "RIGHT")):
            with self.subTest(route=index):
                rig = polarity_rig(index, 1, "N")
                c = pc.polarity_route(pc.ROUTE_BASES[index])(rig, rig, rig, rig.messages.append,
                                                              hall=rig, free={"A": ["Loading 1"], "B": ["Loading 3"]})
                self.assertEqual(c.spur_side, side)
                self.assertIsNone(c.start_from_ramp((1, 0, 0, 0)))
                self.assertEqual(c.stage, "AU1_LOCK")

    def test_from_ramp_start_needs_a_front_sensor_for_either_upper_rack(self):
        for index in (1, 3):
            rig = polarity_rig(index, 1, "N")
            c = pc.polarity_route(pc.ROUTE_BASES[index])(rig, rig, rig, rig.messages.append,
                                                          hall=rig, free={"A": ["Loading 1"], "B": ["Loading 3"]})
            self.assertIn("needs a confirmed ramp heading", c.start_from_ramp((0, 0, 1, 1)))

    def test_the_mission_starts_both_upper_rounds_from_the_ramp(self):
        """Round 4 (B upper) reaches AU1_LOCK straight after the home pivot, like round 3."""
        self.assertEqual(pc.FROM_RAMP_ROUNDS, (2, 3))
        rig = PolarityMissionRig("NSNS")
        rig.mission.round_index = 2  # Pretend A upper has just ended.
        rig.mission.pending_round = None
        side_reset = rig.mission._make_home_reset(rig.now)
        self.assertEqual(side_reset.reverse_to_start, False)  # Round 4: stop facing the ramp.
        rig.mission.round_index = 1
        self.assertEqual(rig.mission._make_home_reset(rig.now).reverse_to_start, False)  # Round 3.
        rig.mission.round_index = 0
        self.assertEqual(rig.mission._make_home_reset(rig.now).reverse_to_start, True)  # Round 2.

    def test_upper_bay_end_front_only_rule_is_mirrored_for_b(self):
        for index, pattern in ((1, (0, 1, 0, 0)), (3, (1, 0, 0, 0))):
            with self.subTest(route=index):
                rig = polarity_rig(index, 1, "N")
                c = rig.controller
                begin(rig)
                for unused in range(1):
                    rig.row(c.spur_side)
                rig.pivot_to("SPUR_IN")
                for unused in range(pc.UPPER_RIGHT_ONLY_END_MS // core.POLL_MS + 5):
                    rig.feed("".join(map(str, pattern)))
                    if c.stage != "SPUR_IN" or rig.messages and any("treating as the bay end" in m for m in rig.messages):
                        break
                self.assertTrue(any("treating as the bay end" in m for m in rig.messages))


class UpperReturnCornerTests(unittest.TestCase):
    def test_a_line_just_after_the_start_box_edge_is_not_the_corner(self):
        """30 Nov ramp test: dark fronts then SL 1.75 s after the home base pivot was taken for the corner."""
        rig = polarity_rig(1, 4, "S")
        c = rig.controller
        c._set_side("B")
        c._stage("TO_OUTER_CORNER", rig.now)
        side = "0010" if c.outer_inward == "LEFT" else "0001"
        rig.feed("1100", 20)
        rig.feed("1111", 3)           # The start box edge.
        rig.feed("1100", 3)
        self.assertTrue(c.box_exit_seen)
        rig.feed("0000", 80)          # Fronts dark, drifting (0.8 s).
        rig.feed(side, core.SIDE_CONFIRMATIONS + 5)  # A line at about 1.7 s: not the corner.
        self.assertIsNone(c.action)
        self.assertEqual(c.stage, "TO_OUTER_CORNER")
        rig.feed("1100", pc.OUTER_CORNER_IGNORE_MS // core.POLL_MS)
        rig.feed("0000", 3)
        rig.feed(side, core.SIDE_CONFIRMATIONS)  # The real corner, long after.
        self.assertIsNotNone(c.action)


class CornerSideQuietTests(unittest.TestCase):
    def cross_corner_rig(self):
        rig = polarity_rig(0, 1, "S")
        c = rig.controller
        c.cross = True
        c.delivery_side = "B"
        c.destination = "Loading 3"
        c._stage("TO_CROSS_CORNER", rig.now)
        return rig, c

    def test_corner_ignored_when_a_side_line_was_seen_less_than_1_5_s_before(self):
        """30 Nov: SL seen again 0.8 s after the last branch was taken for the bottom corner."""
        rig, c = self.cross_corner_rig()
        left = "0010" if c.home_corner == "LEFT" else "0001"
        rig.feed("1100", 30)
        rig.feed("1110" if c.home_corner == "LEFT" else "1101", 5)  # A branch.
        rig.feed("1100", 4)
        rig.feed("0000", 3)  # Drifted off: fronts dark.
        rig.feed(left, core.SIDE_CONFIRMATIONS + 10)  # Side line again 0.1-0.2 s later.
        self.assertIsNone(c.action)
        self.assertEqual(c.stage, "TO_CROSS_CORNER")

    def test_corner_accepted_after_a_quiet_stretch(self):
        rig, c = self.cross_corner_rig()
        left = "0010" if c.home_corner == "LEFT" else "0001"
        rig.feed("1110" if c.home_corner == "LEFT" else "1101", 5)
        rig.feed("1100", pc.CORNER_SIDE_QUIET_MS // core.POLL_MS + 2)
        rig.feed("0000", 3)
        rig.feed(left, core.SIDE_CONFIRMATIONS)
        self.assertIsNotNone(c.action)


class RampClimbSteeringTests(unittest.TestCase):
    def test_ramp_climb_keeps_the_steering_difference_at_full_power(self):
        """30 Nov: at 1.0 the clipped outer wheel halved the correction and the robot veered."""
        rig = polarity_rig(1, 1, "S")
        c = rig.controller
        c._stage("AU1_LOCK", rig.now)
        rig.feed("1000", 8)  # Only FL on the line: steer left, fully ramped.
        left, right = rig.command
        self.assertAlmostEqual(right, 1.0, places=3)
        self.assertAlmostEqual(right - left, 2 * core.ONE_SIDE_STEER, places=3)


class MainLineSteeringTests(unittest.TestCase):
    def test_keep_difference_drive_slows_the_inner_wheel(self):
        written = []

        class Raw:
            def write(self, left, right):
                written.append((round(left, 3), round(right, 3)))

            def stop(self):
                pass

        drive = pc._KeepDifferenceDrive(Raw())
        drive.write(1.12, 0.88)
        drive.write(0.9, 0.9)
        drive.write(0.88, 1.12)
        self.assertEqual(written, [(1.0, 0.76), (0.9, 0.9), (0.76, 1.0)])


class LowerPickupTurnContactTests(unittest.TestCase):
    def test_a_lower_loaded_turn_contacts_per_bay(self):
        """30 Nov: A6L stopped on the 4th contact, the bay line facing back in (360 turn)."""
        rig = polarity_rig(0, 1, "S")
        controller = rig.controller
        self.assertEqual(controller.slots[5], "A6L")
        expected = {1: 1, 2: 4, 3: 4, 4: 4, 5: 4, 6: pc.A6L_PICKUP_TURN_CONTACTS}
        self.assertEqual(pc.A6L_PICKUP_TURN_CONTACTS, 3)
        for bay, contacts in expected.items():
            controller.bay = bay
            self.assertEqual(controller._loaded_turn_contacts(), contacts, "bay %d" % bay)

    def test_b_lower_loaded_turn_counts_by_bay(self):
        rig = polarity_rig(2, 1, "S")
        self.assertEqual(rig.controller.profile["name"], "B lower")
        for bay in range(1, 7):
            rig.controller.bay = bay
            self.assertEqual(rig.controller._loaded_turn_contacts(), 1 if bay == 1 else 3, "bay %d" % bay)

    def test_upper_racks_ignore_the_lower_turn_table(self):
        for index in (1, 3):
            rig = polarity_rig(index, 1, "S")
            rig.controller.bay = 6
            self.assertEqual(rig.controller._loaded_turn_contacts(), rig.controller.pickup_turn_contacts)


class DescentCrossingTests(unittest.TestCase):
    def test_staggered_sides_count_as_a_crossing(self):
        gate = pc._PairCrossingGate()
        for unused in range(core.SIDE_CONFIRMATIONS):
            self.assertFalse(gate.observe((1, 1, 0, 0)))
        self.assertFalse(gate.observe((1, 1, 1, 0)))  # Left side first...
        self.assertFalse(gate.observe((1, 1, 0, 0)))
        self.assertTrue(gate.observe((1, 1, 0, 1)))   # ...right side soon after.
        self.assertFalse(gate.observe((1, 1, 1, 1)))  # Needs to clear before the next one.

    def test_sides_too_far_apart_do_not_count(self):
        gate = pc._PairCrossingGate(window=3)
        for unused in range(core.SIDE_CONFIRMATIONS):
            gate.observe((1, 1, 0, 0))
        gate.observe((1, 1, 1, 0))
        for unused in range(5):
            gate.observe((1, 1, 1, 0))
        self.assertTrue(gate.observe((1, 1, 0, 1)))  # Left still recent: counts.
        gate = pc._PairCrossingGate(window=3)
        for unused in range(core.SIDE_CONFIRMATIONS):
            gate.observe((1, 1, 0, 0))
        gate.observe((1, 1, 1, 0))
        for unused in range(5):
            gate.observe((1, 1, 0, 0))  # Sides clear again: re-armed, left forgotten.
        self.assertFalse(gate.observe((1, 1, 0, 1)))

    def test_upper_routes_use_the_staggered_gate(self):
        self.assertIsInstance(polarity_rig(1, 1, "N").controller.crossing, pc._PairCrossingGate)
        self.assertNotIsInstance(polarity_rig(0, 1, "N").controller.crossing, pc._PairCrossingGate)


class UpperSpurEndTests(unittest.TestCase):
    def test_short_upper_bay_line_end_counts_after_400_ms(self):
        """26 Nov A3U: ~750 ms on the line, then dark; must count as the bay end."""
        for index, ends in ((1, True), (0, None)):
            rig = polarity_rig(index, 6, "N")
            c = rig.controller
            c.stage = "SPUR_IN"
            c._reset(rig.now)
            for unused in range(750 // core.POLL_MS):
                rig.now += core.POLL_MS
                c._observe_spur_end((1, 1, 0, 0), rig.now)
            rig.now += core.POLL_MS
            self.assertEqual(c._observe_spur_end((0, 0, 0, 0), rig.now), ends, index)

    def test_front_right_only_for_3_s_is_the_upper_bay_end(self):
        for index, ends in ((1, True), (0, False)):
            rig = polarity_rig(index, 6, "N")
            c = rig.controller
            c.stage = "SPUR_IN"
            c._reset(rig.now)
            results = []
            for unused in range(pc.UPPER_RIGHT_ONLY_END_MS // core.POLL_MS):
                rig.now += core.POLL_MS
                results.append(c._observe_spur_end((0, 1, 0, 0), rig.now))
            self.assertTrue(all(r is None for r in results[:-1]), index)
            rig.now += core.POLL_MS
            result = c._observe_spur_end((0, 1, 0, 0), rig.now)
            self.assertEqual(result is True, ends, index)

    def test_front_right_timer_resets_on_any_other_reading(self):
        rig = polarity_rig(1, 6, "N")
        c = rig.controller
        c.stage = "SPUR_IN"
        c._reset(rig.now)
        for unused in range(pc.UPPER_RIGHT_ONLY_END_MS // core.POLL_MS - 5):
            rig.now += core.POLL_MS
            c._observe_spur_end((0, 1, 0, 0), rig.now)
        rig.now += core.POLL_MS
        c._observe_spur_end((1, 1, 0, 0), rig.now)  # Both on: timer resets.
        for unused in range(10):
            rig.now += core.POLL_MS
            self.assertIsNot(c._observe_spur_end((0, 1, 0, 0), rig.now), True)

    def test_one_front_off_does_not_end_upper_line_by_default(self):
        self.assertFalse(pc.UPPER_END_ON_ONE_FRONT)
        rig = polarity_rig(1, 6, "N")
        c = rig.controller
        c.stage = "SPUR_IN"
        c._reset(rig.now)
        for unused in range(core.PICKUP_SPUR_MIN_MS // core.POLL_MS + 2):
            rig.now += core.POLL_MS
            c._observe_spur_end((1, 1, 0, 0), rig.now)
        rig.now += core.POLL_MS
        self.assertIsNone(c._observe_spur_end((1, 0, 0, 0), rig.now))  # Crooked, not the end.
        rig.now += core.POLL_MS
        self.assertTrue(c._observe_spur_end((0, 0, 0, 0), rig.now))  # Both dark: the end.

    def test_upper_line_end_when_either_front_goes_off_once_armed(self):
        self.addCleanup(setattr, pc, "UPPER_END_ON_ONE_FRONT", pc.UPPER_END_ON_ONE_FRONT)
        pc.UPPER_END_ON_ONE_FRONT = True  # Optional rule, off by default.
        for index, pattern, ends in ((1, (1, 0, 0, 0), True), (1, (0, 1, 1, 1), True),
                                     (0, (1, 0, 0, 0), None)):
            rig = polarity_rig(index, 6, "N")
            c = rig.controller
            c.stage = "SPUR_IN"
            c._reset(rig.now)
            rig.now += core.POLL_MS
            self.assertIsNone(c._observe_spur_end((1, 0, 0, 0), rig.now))  # Not armed yet.
            for unused in range(core.PICKUP_SPUR_MIN_MS // core.POLL_MS + 2):
                rig.now += core.POLL_MS
                self.assertIsNone(c._observe_spur_end((1, 1, 0, 0), rig.now))
            rig.now += core.POLL_MS
            self.assertEqual(c._observe_spur_end(pattern, rig.now), ends, index)

    def test_upper_line_end_on_first_dark_reading_lower_needs_three(self):
        for index, needed in ((1, pc.UPPER_SPUR_END_CONFIRMATIONS), (0, core.MARKER_CONFIRMATIONS)):
            rig = polarity_rig(index, 6, "N")
            c = rig.controller
            c.stage = "SPUR_IN"
            c._reset(rig.now)
            for unused in range(core.PICKUP_SPUR_MIN_MS // core.POLL_MS + 2):
                rig.now += core.POLL_MS
                self.assertIsNone(c._observe_spur_end((1, 1, 0, 0), rig.now))
            results = []
            for unused in range(needed):
                rig.now += core.POLL_MS
                results.append(c._observe_spur_end((0, 0, 0, 0), rig.now))
            self.assertEqual(results[-1], True, index)
            self.assertTrue(all(r is False for r in results[:-1]), index)


class RampClimbTests(unittest.TestCase):
    def test_climb_at_full_power_capped_then_rows_at_ramp_duty(self):
        rig = polarity_rig(1, 6, "N")
        c = rig.controller
        self.assertIsNone(c.start_from_ramp((1, 1, 1, 1)))
        self.assertEqual(c.stage, "AU1_LOCK")
        rig.feed("1100", 3)
        self.assertEqual(rig.command, (1.0, 1.0))
        rig.feed("0100", 5)  # Steering: inner wheel slows, outer stays at 1.0.
        self.assertTrue(max(rig.command) <= 1.0 and min(rig.command) < 1.0)
        self.assertEqual(c.profile["ramp_duty"], pc.POLARITY_RAMP_DUTY)
        rig.until(lambda: c.stage == "COUNT_FIRST")
        rig.feed("1100", 10)
        self.assertEqual(rig.command, (pc.POLARITY_RAMP_DUTY,) * 2)


class PolarityRouteTests(unittest.TestCase):
    def test_a_upper_ramp_approach_without_a_crossing_times_out(self):
        rig = polarity_rig(1, 1, "N")
        c = rig.controller
        self.assertIsNone(c.start_from_ramp((1, 0, 0, 0)))
        rig.feed("1100", core.SIDE_CONFIRMATIONS)
        rig.feed("1110", core.MARKER_CONFIRMATIONS)
        self.assertIsNone(c.action)
        rig.now += c.profile["leg_timeout_ms"]
        self.assertIn("AU1_LOCK stage timed out", rig.feed("1110"))
        self.assertEqual(rig.command, (0, 0))

    def test_same_side_picks_first_magnet_and_uses_usual_loading(self):
        # (route index, polarity on its own side)
        for index, polarity in ((0, "N"), (1, "N"), (2, "S"), (3, "S")):
            with self.subTest(route=index):
                rig = polarity_rig(index, 3, polarity)
                c = rig.controller
                begin(rig)
                for bay in (1, 2, 3):
                    rig.visit(bay, take=bay == 3)
                self.assertEqual(c.destination, c.profile["destination"])
                self.assertIn(c.destination, rig.free[pc.POLARITY_SIDE[polarity]])
                self.assertIn("route test complete", loading_and_home(rig))
                self.assertNotIn(c.destination, rig.free[pc.POLARITY_SIDE[polarity]])
                self.assertEqual([e[1] for e in rig.servo], ["CLOSE", "UP", "DOWN", "OPEN"])
                self.assertTrue(all(e[2] == 3 for e in rig.servo))

    def test_destination_falls_back_to_free_loading_on_that_side(self):
        rig = polarity_rig(0, 2, "N", free={"A": ["Loading 2"], "B": ["Loading 3", "Loading 4"]})
        begin(rig)
        rig.visit(1)
        rig.visit(2, take=True)
        self.assertEqual(rig.controller.destination, "Loading 2")
        self.assertEqual(rig.free["A"], ["Loading 2"])
        self.assertIn("route test complete", loading_and_home(rig))
        self.assertEqual(rig.free["A"], [])

    def test_empty_a_lower_bays_use_their_configured_turn_after_reversing(self):
        rig = polarity_rig(0, None, None)
        c = rig.controller
        begin(rig)
        for unused in range(3):
            rig.row(c.spur_side)
        rig.pivot_to("SPUR_IN")
        for bay in range(1, 7):
            with self.subTest(bay=bay):
                self.assertEqual(c.bay, bay)
                rig.line_end()
                self.assertFalse(c.pickup_commanded)
                rig.until(lambda: rig.command == (-0.60, -0.60))
                action = c.action
                label = "BAY LINK PIVOT LEFT" if bay < 6 else "TURN 180"
                rig.until(lambda: label in c.action.label)
                rig.until(lambda: rig.command != (0, 0), "0000")
                self.assertEqual(rig.command, (-0.55, 0.55))
                if bay < 6:
                    self.assertEqual(action.second_side, "RIGHT")
                    rig.next_bay()
        rig.turnaround()
        self.assertEqual(c.stage, "SPUR_EXIT")
        self.assertEqual(rig.servo, [])

    def b1l_loading_4_return(self):
        rig = polarity_rig(2, 1, "S", free={"A": [], "B": ["Loading 4"]})
        begin(rig)
        for unused in range(3):
            rig.row("LEFT")
        rig.pivot_to("SPUR_IN")
        rig.line_end()
        rig.turnaround()
        rig.feed("1100")
        rig.feed("1111")
        rig.pivot_to("COUNT_LOADING")
        return rig

    def test_b1l_takes_first_fresh_right_signal_and_opens_at_loading_4(self):
        rig = self.b1l_loading_4_return()
        c = rig.controller
        rig.feed("1101", core.SIDE_CONFIRMATIONS)  # Exit marker still under the right sensor.
        self.assertIsNone(c.action)
        rig.row("LEFT")
        self.assertIsNone(c.action)
        rig.clear_b_lower_rack()
        rig.feed("1101")  # Single right-only sample after the gap.
        self.assertEqual(c.branch.count, 1)
        self.assertEqual(c.action.side, "RIGHT")
        self.assertIn("Pivoting RIGHT into Loading 4", rig.messages)
        rig.pivot_to("LOADING_FORWARD")
        rig.until(lambda: any(command == "OPEN" for _, command, _ in rig.servo))
        self.assertEqual(c.destination, "Loading 4")

    def test_b_lower_uses_clear_gap_then_loading_4_and_3_from_each_pickup(self):
        for bay in range(1, 7):
            for destination, target in (("Loading 4", 1), ("Loading 3", 2)):
                with self.subTest(bay=bay, destination=destination):
                    rig = polarity_rig(2, bay, "S", free={"A": [], "B": [destination]})
                    c = rig.controller
                    begin(rig)
                    for current in range(1, bay + 1):
                        rig.visit(current, take=current == bay)
                    rig.feed("1101", 2100 // core.POLL_MS)  # A held line never starts the timer.
                    for marker in ("1101", "1110", "1111"):
                        rig.feed("1100", 2000 // core.POLL_MS - 1)
                        rig.feed(marker)  # Either side interrupts a 1.99 s gap.
                        self.assertEqual(c.branch.count, 0)
                        self.assertIsNone(c.action)
                    for number in range(1, target + 1):
                        # First right arrives exactly 2 s after both sides clear.
                        rig.feed("1100", 2000 // core.POLL_MS if number == 1 else core.SIDE_CONFIRMATIONS)
                        rig.feed("1101")
                        self.assertEqual(c.branch.count, number)
                        if number < target:
                            rig.feed("1101", core.SIDE_CONFIRMATIONS)
                            self.assertEqual(c.branch.count, number)
                            self.assertIsNone(c.action)
                    self.assertEqual(c.action.side, "RIGHT")
                    self.assertIn("Pivoting RIGHT into " + destination, rig.messages)

    def test_b1l_loading_4_entry_timeout_keeps_box(self):
        rig = self.b1l_loading_4_return()
        c = rig.controller
        elapsed = rig.diff_ms(rig.now, c.rack_clear_since)
        self.assertGreater(elapsed, 0)  # Already clear during the exit pivot.
        self.assertLess(elapsed, 2000)
        rig.feed("1100", (2000 - elapsed) // core.POLL_MS - 1)
        rig.feed("1101")
        rig.now += c.action.axle_ms + core.PIVOT_STOP_MS + c.action.timeout_ms
        result = rig.feed("0000")
        self.assertIn("Pivot RIGHT timed out", result)
        self.assertNotIn("OPEN", [command for _, command, _ in rig.servo])
        self.assertEqual(rig.command, (0, 0))
        self.assertFalse(c.dropoff_commanded)
        self.assertEqual(rig.free["B"], ["Loading 4"])

    def test_all_areas_full_leaves_the_box(self):
        rig = polarity_rig(0, 1, "S", free={"A": [], "B": []})
        begin(rig)
        rig.visit(1)
        self.assertEqual(rig.controller.stage, "SPUR_IN")
        self.assertEqual(rig.controller.bay, 2)
        self.assertFalse(rig.controller.pickup_commanded)

    def test_upper_rack_turns_to_polarity_side_at_ramp_base(self):
        for index, polarity, side in ((1, "S", "B"), (3, "N", "A")):
            with self.subTest(route=index):
                rig = polarity_rig(index, 2, polarity)
                c = rig.controller
                begin(rig)
                rig.visit(1)
                rig.visit(2, take=True)
                self.assertEqual(c.rack, side)
                self.assertEqual(c.destination, pc.SIDE_LOADINGS[side][0])
                self.assertIn("route test complete", loading_and_home(rig))

    def test_lower_rack_other_side_crosses_via_bottom_line(self):
        for index, polarity, new_side in ((0, "S", "B"), (2, "N", "A")):
            with self.subTest(route=index):
                rig = polarity_rig(index, 4, polarity)
                c = rig.controller
                old_corner = c.home_corner
                begin(rig)
                for bay in (1, 2, 3):
                    rig.visit(bay)
                self.assertEqual(c.bay, 4)
                rig.line_end()
                rig.turnaround()
                rig.feed("1100")
                rig.feed("1111")
                rig.pivot_to("TO_CROSS_CORNER")  # Was COUNT_LOADING for this aisle.
                self.assertTrue(c.cross)
                # Down the aisle: side branches are ignored, the corner pivots.
                rig.feed("1101" if old_corner == "LEFT" else "1110", 10)
                self.assertEqual(c.stage, "TO_CROSS_CORNER")
                rig.feed("1100", pc.CORNER_SIDE_QUIET_MS // core.POLL_MS + 2)  # Quiet before the corner.
                rig.feed("0010" if old_corner == "LEFT" else "0001", core.SIDE_CONFIRMATIONS)
                rig.pivot_to("TO_OUTER_CORNER")
                self.assertEqual(c.rack, new_side)
                rig.feed("1101" if new_side == "B" else "1110", 5)  # Home T: keep going.
                self.assertEqual(c.stage, "TO_OUTER_CORNER")
                self.assertIn("route test complete", finish_from_outer_corner(rig))
                self.assertEqual([e[1] for e in rig.servo], ["CLOSE", "UP", "DOWN", "OPEN"])


class HallApproachTests(unittest.TestCase):
    def test_b2l_short_vehicle_trace_reaches_hall_then_picks_or_skips(self):
        for magnet in ("S", None):
            with self.subTest(magnet=magnet):
                rig = polarity_rig(2, 2 if magnet else None, magnet)
                c = rig.controller
                begin(rig)
                rig.visit(1)
                self.assertEqual((c.bay, c.stage), (2, "SPUR_IN"))
                # Sample intervals from the v59 run, starting at B2L spur entry.
                for delay, pattern in ((2, "1100"), (510, "1000"), (102, "1100"),
                                       (102, "1100"), (101, "0000")):
                    rig.now += delay - core.POLL_MS
                    rig.feed(pattern)
                rig.feed("0000")
                self.assertIsNone(c.action)
                rig.feed("0000")
                self.assertIsInstance(c.action, pc._HallApproach)
                self.assertEqual(rig.servo, [])
                if magnet:
                    rig.until(lambda: any(cmd == "CLOSE" for _, cmd, _ in rig.servo), "0000")
                    self.assertIn("Pick SOUTH at B2L -> Loading 3", rig.messages)
                else:
                    rig.until(lambda: "B2L line end: DETECTOR SKIP" in rig.messages, "0000")
                    self.assertEqual(rig.servo, [])

    def test_short_spur_requires_b2l_front_pair_and_enough_visible_travel(self):
        for rack, bay, pattern, visible_ms in ((2, 2, "1000", 710), (2, 2, "1100", 590),
                                               (2, 3, "1100", 710), (0, 2, "1100", 710)):
            with self.subTest(rack=rack, bay=bay, pattern=pattern, visible_ms=visible_ms):
                rig = polarity_rig(rack, bay, "S")
                c = rig.controller
                c.bay = bay
                c._stage("SPUR_IN", rig.now)
                rig.feed(pattern, visible_ms // core.POLL_MS + 1)
                rig.feed("0000", core.MARKER_CONFIRMATIONS)
                self.assertFalse(c.spur_end_armed)
                self.assertIsNone(c.action)
                self.assertEqual(rig.servo, [])

    def test_hall_requires_post_turn_pair_and_accumulated_visible_travel(self):
        for index in range(len(pc.ROUTE_BASES)):
            with self.subTest(round=index):
                rig = polarity_rig(index, 1, "S")
                c = rig.controller
                begin(rig)
                for unused in range(1 if c.upper else 3):
                    rig.row(c.spur_side)
                turn = c.action
                self.assertEqual(c.next_stage, "SPUR_IN")
                rig.feed("0011", core.MARKER_CONFIRMATIONS + 1)
                self.assertIs(c.action, turn)
                self.assertIsNone(c.hall_reading)
                rig.pivot_to("SPUR_IN")
                started = c.stage_started
                self.assertEqual(started, rig.now)
                self.assertGreater(min(rig.command), 0)
                # An early loss cannot become an end by persisting past the boundary.
                rig.feed("1000", 600 // core.POLL_MS + 1)
                rig.feed("0011", core.MARKER_CONFIRMATIONS + 1)
                self.assertEqual(c.spur_visible_ms, 600)
                self.assertFalse(c.spur_pair_seen)
                self.assertIsNone(c.action)
                self.assertIsNone(c.hall_reading)
                self.assertEqual(rig.servo, [])
                rig.feed("1000", 200 // core.POLL_MS + 1)
                self.assertFalse(c.spur_end_armed)
                rig.feed("1100")
                if c.upper:
                    # Upper racks: the first dark reading is the line end (26 Nov).
                    rig.feed("0000", pc.UPPER_SPUR_END_CONFIRMATIONS)
                    self.assertIsInstance(c.action, pc._HallApproach)
                    continue
                rig.feed("0000", core.MARKER_CONFIRMATIONS - 1)
                self.assertIsNone(c.action)
                rig.feed("1001")  # A lit front resets the confirmation.
                rig.feed("0011", core.MARKER_CONFIRMATIONS - 1)
                self.assertIsNone(c.action)
                rig.feed("0011")
                self.assertIsInstance(c.action, pc._HallApproach)

    def test_empty_hall_back_continues_into_link_without_zero_output(self):
        rig = polarity_rig(0, 2, "N")
        begin(rig)
        for _ in range(3):
            rig.row("RIGHT")
        rig.pivot_to("SPUR_IN")
        rig.follow_spur()
        rig.feed("0000", core.MARKER_CONFIRMATIONS)
        rig.until(lambda: rig.command == (-0.60, -0.60), "0000")
        start = len(rig.commands)
        rig.until(lambda: isinstance(rig.controller.action, core._BayLink), "0000")
        link = rig.controller.action
        rig.feed("0000", link.reverse_ms // core.POLL_MS - 1)
        self.assertTrue(all((l, r) == (-0.60, -0.60) for _, l, r in rig.commands[start:]))
        rig.feed("0000")
        self.assertEqual(link.phase, "FIRST_PIVOT")
        self.assertEqual(rig.command, (0, 0))

    def test_recovery_spin_discards_prior_spur_travel(self):
        rig = polarity_rig(0, 1, "N")
        c = rig.controller
        c._stage("SPUR_IN", rig.now)
        rig.feed("1100", 45)
        rig.feed("1000")
        rig.feed("0000", 165)
        self.assertLess(rig.command[0], 0)
        rig.feed("1100", 45)
        rig.feed("0000", core.MARKER_CONFIRMATIONS)
        self.assertIsNone(c.action)
        rig.follow_spur()
        rig.feed("0000", core.MARKER_CONFIRMATIONS)
        self.assertIsInstance(c.action, pc._HallApproach)

    def test_bay_end_drives_in_reads_then_backs_up_the_same_time(self):
        rig = polarity_rig(2, 1, "S")
        c = rig.controller
        begin(rig)
        for unused in range(3):
            rig.row(c.spur_side)
        rig.pivot_to("SPUR_IN")
        rig.follow_spur()
        rig.feed("0000")
        self.assertLess(rig.diff_ms(rig.now, c.stage_started), 1290)
        self.assertEqual(c.end_samples, 1)
        rig.feed("0000", core.MARKER_CONFIRMATIONS - 1)
        self.assertIsInstance(c.action, pc._HallApproach)
        start = len(rig.commands)
        rig.until(lambda: not isinstance(c.action, pc._HallApproach), bits="0000")
        moves = [cmd[1:] for cmd in rig.commands[start:]]
        forward = sum(1 for m in moves if m == (0.65, 0.65))
        back = sum(1 for m in moves if m == (-0.60, -0.60))
        self.assertEqual(forward, back)
        self.assertGreaterEqual(forward, pc.HALL_APPROACH_MS // core.POLL_MS - 1)
        self.assertIn("SOUTH", " ".join(rig.messages))
        self.assertTrue(c.pickup_commanded)


class LoadedPickupTurnTests(unittest.TestCase):
    def upper_a_reversing(self, polarity):
        rig = polarity_rig(1, 1, polarity)
        begin(rig)
        rig.row("LEFT")
        rig.pivot_to("SPUR_IN")
        rig.line_end()
        rig.until(lambda: "AU REVERSE" in rig.controller.action.label)
        rig.feed("1100", 110)  # Pass the former one-second reverse.
        self.assertEqual(rig.command, (-0.60, -0.60))
        return rig

    def test_upper_a_loaded_exit_squares_up_and_advances_600_ms(self):
        """26 Nov: each wheel reverses until its own side sensor is on the centre line."""
        for first, polarity in (("1110", "N"), ("1101", "S")):
            with self.subTest(first=first):
                rig = self.upper_a_reversing(polarity)
                rig.feed(first, core.MARKER_CONFIRMATIONS)
                left_done = first == "1110"
                self.assertEqual(rig.command, (0, -0.60) if left_done else (-0.60, 0))
                rig.feed("1111", core.MARKER_CONFIRMATIONS)  # Other side reaches the line.
                self.assertIn("Upper exit: both side sensors on the centre line", rig.messages)
                rig.feed("1100")
                started = rig.now
                rig.feed("1100", 600 // core.POLL_MS - 1)
                self.assertGreater(min(rig.command), 0)
                rig.feed("1100")
                self.assertEqual(rig.diff_ms(rig.now, started), 600)
                self.assertEqual(rig.command, (0, 0))
                rig.feed("0000", core.PIVOT_STOP_MS // core.POLL_MS + 1)
                self.assertLess(rig.command[0], 0)
                self.assertGreater(rig.command[1], 0)
                rig.exit_pivot_to("COUNT_DOWN_ROWS")
                self.assertIn("UP", [event[1] for event in rig.servo])

    def test_upper_exit_square_up_after_long_reverse_turns_anyway(self):
        """26 Nov log: left side on at 3.85 s of the 4 s reverse; it stopped instead of turning."""
        rig = polarity_rig(1, 1, "S")
        begin(rig)
        rig.row("LEFT")
        rig.pivot_to("SPUR_IN")
        rig.line_end()
        rig.until(lambda: "AU REVERSE" in rig.controller.action.label)
        rig.feed("0000", 3000 // core.POLL_MS)  # Long reverse, inside the 4 s limit.
        rig.feed("0010", pc.UPPER_EXIT_SQUARE_UP_MS // core.POLL_MS + core.MARKER_CONFIRMATIONS + 1)
        self.assertIsNone(rig.controller.terminal)
        self.assertIn("Upper exit: one side on the centre line; square-up time up, turning",
                      rig.messages)

    def test_upper_exit_reverse_allows_more_than_four_seconds(self):
        """26 Nov log: from A3U it was still in the bay after 4 s of reversing."""
        rig = polarity_rig(1, 1, "S")
        begin(rig)
        rig.row("LEFT")
        rig.pivot_to("SPUR_IN")
        rig.line_end()
        rig.until(lambda: "AU REVERSE" in rig.controller.action.label)
        rig.feed("0100", 5500 // core.POLL_MS)
        self.assertIsNone(rig.controller.terminal)
        self.assertLess(max(rig.command), 0)  # Still reversing.
        rig.feed("1111", core.MARKER_CONFIRMATIONS)
        self.assertIn("Upper exit: both side sensors on the centre line", rig.messages)

    def test_upper_a_missing_side_or_operator_stop_latches(self):
        for operator_stop in (True, False):
            rig = self.upper_a_reversing("N")
            if operator_stop:
                rig.controller.stop("Operator stop")
            else:
                rig.feed("1100", pc.UPPER_EXIT_REVERSE_TIMEOUT_MS // core.POLL_MS)
                self.assertIn("reverse timed out", rig.controller.terminal)
            rig.feed("1111", 50)
            self.assertEqual(rig.command, (0, 0))
            self.assertIsNone(rig.controller.action)

    def b1l_spinning(self, polarity):
        rig = polarity_rig(2, 1, polarity)
        begin(rig)
        for _ in range(3):
            rig.row("LEFT")
        rig.pivot_to("SPUR_IN")
        rig.line_end()
        rig.until(lambda: "TURN 180" in rig.controller.action.label)
        rig.until(lambda: rig.command[0] < 0 < rig.command[1], bits="1111")
        return rig

    def test_b1l_drives_forward_on_first_either_front_after_leaving_line(self):
        for polarity, bits in (("N", "1011"), ("S", "0100"), ("S", "1111")):
            with self.subTest(polarity=polarity, bits=bits):
                rig = self.b1l_spinning(polarity)
                rig.feed("1001")  # Still on the starting line.
                self.assertLess(rig.command[0], 0)
                rig.feed("0011")  # Both fronts dark; the sides may be lit.
                self.assertLess(rig.command[0], 0)
                start = len(rig.commands)
                rig.feed(bits)  # First fresh front sample, even before the old minimum turn time.
                self.assertEqual(rig.controller.stage, "SPUR_EXIT")
                self.assertIsNone(rig.controller.action)
                self.assertEqual([cmd[1:] for cmd in rig.commands[start:]], [(0.65, 0.65)])

    def test_b1l_missing_line_stops_at_existing_turn_timeout(self):
        rig = self.b1l_spinning("N")
        rig.feed("0011")
        rig.now += core.TURN_180_TIMEOUT_MS
        self.assertIn("timed out", rig.feed("0011"))
        self.assertEqual(rig.command, (0, 0))

    def test_a1l_and_b2l_keep_their_reverse_and_front_pair_confirmation(self):
        for index, bay, polarity, wheels in ((0, 1, "N", (0.55, -0.55)), (2, 2, "S", (-0.55, 0.55))):
            with self.subTest(route=index):
                rig = polarity_rig(index, bay, polarity)
                c = rig.controller
                begin(rig)
                for unused in range(1 if c.upper else 3):
                    rig.row(c.spur_side)
                rig.pivot_to("SPUR_IN")
                rig.line_end()
                if bay == 2:
                    rig.next_bay()
                    rig.line_end()
                first_pickup_command = len(rig.commands)
                rig.until(lambda: "TURN 180" in c.action.label)
                reverse = [now for now, left, right in rig.commands[first_pickup_command:]
                           if (left, right) == (-0.60, -0.60)]
                expected_ms = 1700
                self.assertEqual(len(reverse), expected_ms // core.POLL_MS)
                self.assertEqual(rig.diff_ms(reverse[-1], reverse[0]) + core.POLL_MS, expected_ms)
                rig.feed("0011", core.PIVOT_STOP_MS // core.POLL_MS - 1)
                start = len(rig.commands)
                rig.feed("0011", core.PIVOT_MIN_MS // core.POLL_MS + 1)

                samples = 2
                for unused in range(c._loaded_turn_contacts() - 1):
                    rig.feed("1110", samples)
                    rig.feed("0011", core.PIVOT_DARK_MS // core.POLL_MS + 1)
                rig.feed("1111", samples - 1)
                rig.feed("1011")  # An incomplete last pair must never pause rotation.
                rig.feed("1101", samples - 1)
                self.assertEqual({command[1:] for command in rig.commands[start:]}, {wheels})
                self.assertEqual(c.stage, "SPUR_IN")
                rig.feed("1101")
                self.assertEqual(c.stage, "SPUR_EXIT")
                self.assertEqual(rig.command, (0.65, 0.65))


class PickupAreaDutyTests(unittest.TestCase):
    def test_boost_starts_on_first_bay_turn_and_ends_when_back_on_the_aisle(self):
        for index, polarity in ((0, "N"), (1, "N"), (2, "S"), (3, "S")):
            with self.subTest(route=index):
                rig = polarity_rig(index, 1, polarity)
                c = rig.controller
                begin(rig)
                rig.feed("1100")
                approach = 0.80 if c.upper else pc.POLARITY_MAIN_DUTY  # Full power on the aisle.
                bias = pc.A_LOWER_BAY_RIGHT_BIAS / 2 if index == 3 else 0
                self.assertEqual(rig.command, (approach + bias, approach - bias))
                for unused in range(1 if c.upper else 3):
                    rig.row(c.spur_side)
                self.assertEqual(rig.command, (0, 0))
                rig.feed("1100")
                self.assertEqual(rig.command, (0.65, 0.65))
                rig.pivot_to("SPUR_IN")
                self.assertEqual(rig.command, (0.65, 0.65))
                rig.line_end()
                if index in (1, 3):  # Upper racks: reverse to the centre line.
                    rig.upper_a_exit()
                else:
                    rig.turnaround()
                    rig.feed("1100")
                    rig.feed("1111")
                    rig.pivot_to("COUNT_DOWN_ROWS" if c.upper else "COUNT_LOADING")
                self.assertEqual(rig.command, (0.60, 0.60))


class LineRecoveryTests(unittest.TestCase):
    def test_a2l_front_dropout_after_link_keeps_both_wheels_forward(self):
        rig = polarity_rig(0, 2, "N")
        c = rig.controller
        begin(rig)
        rig.visit(1)
        self.assertEqual((c.bay, c.stage), (2, "SPUR_IN"))

        prior_reading = c.hall_reading
        rig.feed("0100")
        first = len(rig.commands)
        rig.feed("0000", 2000 // core.POLL_MS - 2)
        self.assertTrue(all(left > 0 and right > 0 for unused, left, right in rig.commands[first:]))
        self.assertIsNone(c.action)
        self.assertIs(c.hall_reading, prior_reading)
        rig.follow_spur()
        rig.feed("0000", core.MARKER_CONFIRMATIONS)
        self.assertIsInstance(c.action, pc._HallApproach)

    def test_turn_to_reacquire_line_uses_opposite_wheels_at_equal_duty(self):
        for index in range(4):
            for visible_side, wheels in (("1000", (-0.55, 0.55)), ("0100", (0.55, -0.55))):
                with self.subTest(route=index, visible_side=visible_side):
                    rig = polarity_rig(index, 1, "N")
                    rig.controller._stage("COUNT_NEXT", rig.now)
                    rig.feed(visible_side, 3)
                    self.assertTrue(all(command > 0 for command in rig.command))
                    first = len(rig.commands)
                    rig.feed("0000", 3)
                    self.assertEqual({command[1:] for command in rig.commands[first:]}, {wheels})
                    rig.feed("1100")
                    self.assertTrue(all(command > 0 for command in rig.command))


class DropoffExitTests(unittest.TestCase):
    def ready_to_reverse(self, index, polarity, release_pattern="1100", bay=2, free=None):
        rig = polarity_rig(index, bay, polarity, free=free)
        c = rig.controller
        begin(rig)
        for current in range(1, bay + 1):
            rig.visit(current, take=current == bay)
        rig.clear_b_lower_rack()
        for unused in range(c._loading_branch_target()):
            rig.row(route_common.opposite(c.spur_side))
        rig.pivot_to("LOADING_FORWARD")
        rig.until(lambda: c.action is not None)
        rig.until(lambda: "REVERSE" in c.action.label, bits=release_pattern)
        return rig

    def test_all_loading_areas_back_up_300_ms_before_release(self):
        for area in ("Loading 1", "Loading 2", "Loading 3", "Loading 4"):
            with self.subTest(area=area):
                rig = polarity_rig(3, 1, "S")
                c = rig.controller
                c.destination, c.pickup_commanded = area, True
                c._stage("LOADING_FORWARD", rig.now)
                rig.feed("1100", core.DROPOFF_FORWARD_MS // core.POLL_MS - 1)
                self.assertTrue(all(duty > 0 for duty in rig.command))
                rig.feed("1101")
                first_reverse = rig.now
                for _ in range(300 // core.POLL_MS):
                    self.assertEqual(rig.command, (-core.REVERSE_DUTY, -core.REVERSE_DUTY))
                    self.assertEqual(rig.servo, [])
                    rig.feed("1101")
                self.assertEqual(rig.diff_ms(rig.now, first_reverse), 300)
                self.assertEqual(rig.command, (0, 0))
                self.assertEqual(c.action.label, "GRIPPER OPEN")
                rig.until(lambda: any(event[1] == "OPEN" for event in rig.servo))
                self.assertEqual([event[1] for event in rig.servo], ["DOWN", "OPEN"])
                self.assertEqual(rig.command, (0, 0))

    def test_stop_during_backoff_keeps_claw_closed(self):
        for area in ("Loading 1", "Loading 2", "Loading 3", "Loading 4"):
            with self.subTest(area=area):
                rig = polarity_rig(3, 1, "S")
                c = rig.controller
                c.destination, c.pickup_commanded = area, True
                c._stage("LOADING_FORWARD", rig.now)
                rig.until(lambda: all(duty < 0 for duty in rig.command))
                c.stop("Stopped by button")
                rig.feed("1100", 400 // core.POLL_MS)
                self.assertEqual(rig.command, (0, 0))
                self.assertEqual(rig.servo, [])

    def test_loading_4_ignores_held_marker_until_it_clears_and_returns(self):
        rig = self.ready_to_reverse(2, "S", "1101", bay=1, free={"A": [], "B": ["Loading 4"]})
        c = rig.controller
        self.assertEqual(c.destination, "Loading 4")
        for bits, ticks in (("1101", 10), ("1100", 2), ("1101", 3), ("1100", 3),
                            ("0101", 2), ("0100", 1), ("0101", 2)):
            rig.feed(bits, ticks)
            self.assertEqual(c.action.motion.label, "REVERSE")
            self.assertEqual(rig.command, (-core.REVERSE_DUTY, -core.REVERSE_DUTY))
        rig.feed("0101")
        self.assertEqual(c.action.motion.label, "PIVOT LEFT")

    def test_loading_3_accepts_next_marker_when_reverse_starts_clear(self):
        rig = self.ready_to_reverse(2, "S")
        self.assertEqual(rig.controller.destination, "Loading 3")
        rig.feed("0101", 2)
        self.assertEqual(rig.controller.action.motion.label, "REVERSE")
        rig.feed("0101")
        self.assertEqual(rig.controller.action.motion.label, "PIVOT LEFT")

    def test_straight_reverse_until_either_side_starts_home_pivot(self):
        for index, polarity, side in ((0, "N", "RIGHT"), (2, "S", "LEFT")):
            for marker in ("0010", "0001", "0011"):
                with self.subTest(route=index, marker=marker):
                    rig = self.ready_to_reverse(index, polarity)
                    c = rig.controller
                    self.assertEqual(rig.servo[-1][1], "OPEN")
                    for pattern in ("1100", "1000", "0100", "0000"):
                        rig.feed(pattern, 10)
                        self.assertEqual(rig.command, (-0.60, -0.60))
                    rig.feed(marker, core.MARKER_CONFIRMATIONS - 1)
                    self.assertEqual(c.action.motion.label, "REVERSE")
                    rig.feed(marker)
                    self.assertEqual(c.action.motion.label, "PIVOT " + side)
                    turn = len(rig.commands)
                    rig.feed("0011", (core.PIVOT_STOP_MS + core.PIVOT_MIN_MS
                                     + core.PIVOT_DARK_MS) // core.POLL_MS + 2)
                    expected = (core.PIVOT_DUTY, -core.PIVOT_DUTY)
                    if side == "LEFT":
                        expected = expected[::-1]
                    self.assertEqual(rig.command, expected)
                    self.assertFalse(any(left > 0 and right > 0 for _, left, right in rig.commands[turn:]))
                    rig.feed("1100", core.PIVOT_CONFIRMATIONS)
                    self.assertEqual(c.stage, "TO_HOME_CORNER")
                    self.assertEqual(rig.command, (core.FOLLOW_DUTY, core.RIGHT_FOLLOW_DUTY))

    def test_reverse_without_a_side_marker_times_out_without_counting_a_dropoff(self):
        for pattern in ("1100", "1101"):
            with self.subTest(pattern=pattern):
                rig = self.ready_to_reverse(0, "N", pattern)
                rig.feed(pattern, 10)
                rig.now = rig.controller.action.motion.started + core.REVERSE_TIMEOUT_MS - core.POLL_MS
                self.assertIn("reverse timed out", rig.feed(pattern))
                self.assertFalse(rig.controller.dropoff_commanded)
                self.assertEqual(rig.command, (0, 0))


class RampDutyTests(unittest.TestCase):
    def test_upper_racks_use_the_polarity_ramp_duty(self):
        for index, upper in ((0, False), (1, True), (2, False), (3, True)):
            rig = polarity_rig(index, 1, "N")
            if upper:
                self.assertEqual(rig.controller.profile["ramp_duty"], pc.POLARITY_RAMP_DUTY)


class PivotDutyTests(unittest.TestCase):
    def test_all_routes_use_fifty_five_percent_when_turning_into_first_spur(self):
        for index in range(4):
            with self.subTest(route=index):
                rig = polarity_rig(index, 1, "N")
                c = rig.controller
                begin(rig)
                for unused in range(1 if c.upper else 3):
                    rig.row(c.spur_side)
                start = len(rig.commands)
                rig.pivot_to("SPUR_IN")
                pivots = {cmd[1:] for cmd in rig.commands[start:] if cmd[1] * cmd[2] < 0}
                expected = (-0.55, 0.55) if c.spur_side == "LEFT" else (0.55, -0.55)
                self.assertEqual(pivots, {expected})


class PolarityMissionRig(MissionRig):
    def __init__(self, polarities):
        Rig.__init__(self)
        self.polarities = polarities
        self.mission = pc.PolarityMission(self, self, self, self.messages.append, hall=self,
                                          light=GreenLight(True), leds=FakeLeds())
        self.mission.start((1, 1, 1, 1))
        self.controller = self.mission.current

    def calibrate(self):
        self.baseline = 1.9
        return self.baseline

    def classify(self, threshold_v=None):
        polarity = self.polarities[self.mission.round_index] if self.controller.bay == 1 else None
        return polarity, {"N": 2.2, "S": 1.6, None: 1.9}[polarity]

    def line_end(self):
        super().line_end()
        self.until(lambda: not isinstance(self.controller.action, pc._HallApproach), bits="0000")

    def begin_current(self):
        c = self.controller
        if c.stage == "AU1_LOCK":
            self.until(lambda: c.stage == "COUNT_FIRST")
        elif c.stage == "COUNT_FIRST" and self.mission.round_index == 1:
            # The fourth baseline marker already turned us onto the B-lower aisle.
            return
        elif not c.upper:
            # Lower-rack departure from the box (by rack, not round number).
            first_a = c.profile["rack"] == "A"
            self.feed("1111", 60 + route_common.lower.START_FORWARD_MS // core.POLL_MS)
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

    def start_a_cross_side_return(self):
        """Pick a south box on A lower and cross the baseline to unload on side B."""
        self.begin_current()
        self.visit_first_pickup("TO_CROSS_CORNER")
        self.feed("1100", pc.CORNER_SIDE_QUIET_MS // core.POLL_MS + 2)
        self.feed("0010", core.SIDE_CONFIRMATIONS)
        self.pivot_to("TO_OUTER_CORNER")

    def visit_first_pickup(self, return_stage):
        c = self.controller
        for unused in range(c.first_bay_branches):
            self.row(c.spur_side)
        self.pivot_to("SPUR_IN")
        self.line_end()
        if self.controller.upper:  # A upper and (mirrored) B upper.
            self.upper_a_exit()
            return
        self.turnaround()
        self.feed("1100")
        self.feed("1111")
        self.pivot_to(return_stage)

    def reset_to_next(self):
        previous = self.mission.round_index
        side = "LEFT" if self.controller.rack == "A" else "RIGHT"
        if self.mission.state != "RESET_HOME" or self.mission.reset.pivot.side != side:
            raise AssertionError("Home reset did not start on the delivery side")
        axle_ms = self.mission.reset.pivot.pivot.axle_ms
        self.feed("1100", (axle_ms + core.PIVOT_STOP_MS) // core.POLL_MS)
        self.feed("0000", (core.PIVOT_MIN_MS + core.PIVOT_DARK_MS) // core.POLL_MS + 2)
        if previous + 1 in pc.FROM_RAMP_ROUNDS:  # Upper racks start from the home pivot.
            self.until(lambda: self.mission.round_index == previous + 1)
            return
        self.until(lambda: self.mission.reset.started is not None)
        self.feed("1111", core.HOME_RESET_CONFIRMATIONS)
        self.until(lambda: self.mission.round_index == previous + 1, "1111")


class LowerRackHandoffTests(unittest.TestCase):
    def south_dropoff(self, loading):
        rig = PolarityMissionRig("SNNS")
        if loading == 4:
            rig.mission.free["B"].remove("Loading 3")
        rig.start_a_cross_side_return()
        rig.feed("1100", pc.OUTER_CORNER_IGNORE_MS // core.POLL_MS + 2)
        rig.feed("0010", core.SIDE_CONFIRMATIONS)
        rig.pivot_to("COUNT_OUTER_LOADING")
        reach_dropoff_pivot(rig)
        self.assertEqual(rig.controller.destination, "Loading %d" % loading)
        self.assertIn("Dropoff: side marker confirmed, pivoting RIGHT", rig.messages)
        self.assertEqual(rig.mission.round_index, 0)
        return rig

    def test_south_dropoff_counts_only_fresh_left_spurs_to_b1l(self):
        for loading, remaining in ((3, 2), (4, 1)):
            with self.subTest(loading=loading):
                rig = self.south_dropoff(loading)
                a = rig.controller
                servo = list(rig.servo)
                rig.pivot_to("COUNT_FIRST")
                b = rig.controller
                self.assertEqual((b.profile["name"], b.branch.count, b.first_bay_branches),
                                 ("B lower", 0, remaining))
                self.assertTrue(a.delivered and a.dropoff_commanded and a.route_complete)
                self.assertNotIn(a.destination, rig.mission.free["B"])
                self.assertEqual(rig.mission.completed_rounds, 1)
                self.assertEqual(rig.servo, servo)
                rig.feed("1110", core.SIDE_CONFIRMATIONS * 2)  # Still on the unloading spur.
                self.assertEqual(b.branch.count, 0)
                rig.row("RIGHT")
                self.assertEqual(b.branch.count, 0)
                for _ in range(remaining - 1):
                    rig.row("LEFT")
                    self.assertIsNone(b.action)
                rig.row("LEFT")
                self.assertIn("PIVOT LEFT", b.action.label)
                rig.pivot_to("SPUR_IN")
                self.assertEqual(b.slots[b.bay - 1], "B1L")

    def test_failed_south_exit_turn_does_not_start_b_lower(self):
        rig = self.south_dropoff(3)
        rig.now += core.PIVOT_STOP_MS + core.PIVOT_TIMEOUT_MS
        rig.feed("0000")
        self.assertEqual(rig.mission.state, "STOPPED")
        self.assertEqual(rig.mission.completed_rounds, 0)
        self.assertEqual(rig.command, (0, 0))

    def reach_connector(self):
        rig = PolarityMissionRig("NSNS")
        rig.begin_current()
        rig.visit_first_pickup("COUNT_LOADING")
        reach_finish_leg(rig)
        self.assertEqual(rig.mission.round_index, 0)
        return rig

    def test_four_distinct_left_lines_turn_into_the_aisle_before_counting_b1l(self):
        rig = self.reach_connector()
        a = rig.controller
        n = core.SIDE_CONFIRMATIONS
        servo = list(rig.servo)

        # The signal still high from the preceding turn is not a fresh marker.
        rig.feed("1110", n + 4)
        rig.feed("1101", n + 2)
        rig.feed("1110", n - 1)  # Short left flash.
        for marker in ("1110", "1111", "0010"):
            rig.feed("1101", n)  # Left clears with right still high.
            rig.feed(marker, n + 5)  # A wide stripe still counts only once.
            rig.feed("1100", n - 1)  # Too short to rearm.
            rig.feed(marker, n + 2)
            self.assertIsNone(a.action)
            self.assertEqual(rig.mission.round_index, 0)
            self.assertEqual(rig.mission.completed_rounds, 0)
            self.assertGreater(min(rig.command), 0)

        rig.feed("1100", n)
        self.assertEqual(a.stage, "TO_FIRST_CORNER")
        # The same departure guard and corner test as on A, with sides mirrored.
        rig.feed("0010", n)
        self.assertIsNone(a.action)
        rig.until(lambda: rig.diff_ms(rig.now, a.departure_started) >= core.START_SIDE_IGNORE_MS)
        for pattern in ("1110", "1010", "0110", "0011", "0001"):
            rig.feed(pattern, n)
            self.assertIsNone(a.action, pattern)
        rig.feed("0010", n - 1)
        self.assertIsNone(a.action)
        rig.feed("0010")
        self.assertEqual(a.action.side, "LEFT")
        self.assertIs(rig.controller, a)
        self.assertEqual(rig.mission.completed_rounds, 0)
        rig.feed("1100", (core.AXLE_ALIGN_MS + core.PIVOT_STOP_MS) // core.POLL_MS)
        rig.feed("0000", (core.PIVOT_MIN_MS + core.PIVOT_DARK_MS) // core.POLL_MS + 2)
        self.assertLess(rig.command[0], 0)
        self.assertGreater(rig.command[1], 0)
        self.assertIs(rig.controller, a)
        rig.until(lambda: rig.mission.round_index == 1, "1100", limit=10)

        b = rig.controller
        self.assertEqual((b.profile["name"], b.stage, b.branch.count), ("B lower", "COUNT_FIRST", 0))
        self.assertEqual(rig.mission.completed_rounds, 1)
        self.assertEqual([cmd[1:] for cmd in rig.commands if cmd[0] == rig.now],
                         [(core.FOLLOW_DUTY, core.RIGHT_FOLLOW_DUTY)])
        self.assertEqual(rig.servo, servo)
        self.assertNotIn("Loading 1", rig.mission.free["A"])
        for _ in range(2):
            rig.row("LEFT")
            self.assertIsNone(b.action)
        rig.row("LEFT")
        rig.pivot_to("SPUR_IN")
        self.assertEqual(b.slots[b.bay - 1], "B1L")

    def test_missing_fourth_marker_stops_on_the_route_deadline(self):
        rig = self.reach_connector()
        for _ in range(3):
            rig.row("LEFT")
        rig.now = (rig.now + rig.controller.profile["leg_timeout_ms"]) % rig.PERIOD
        rig.feed("1100")
        self.assertEqual(rig.mission.state, "STOPPED")
        self.assertEqual(rig.command, (0, 0))
        self.assertEqual(rig.mission.round_index, 0)

    def test_failed_fourth_marker_pivot_cannot_start_b_lower(self):
        rig = self.reach_connector()
        for _ in range(3):
            rig.row("LEFT")
        rig.feed("1100", core.SIDE_CONFIRMATIONS)
        rig.until(lambda: rig.diff_ms(rig.now, rig.controller.departure_started) >= core.START_SIDE_IGNORE_MS)
        rig.feed("0010", core.SIDE_CONFIRMATIONS)
        self.assertIsNotNone(rig.controller.action)
        rig.now += core.AXLE_ALIGN_MS + core.PIVOT_STOP_MS + core.PIVOT_TIMEOUT_MS
        rig.feed("0000")
        self.assertEqual(rig.mission.state, "STOPPED")
        self.assertEqual(rig.mission.round_index, 0)
        self.assertEqual(rig.mission.completed_rounds, 0)
        self.assertEqual(rig.command, (0, 0))


class PolarityMissionTests(unittest.TestCase):
    def setUp(self):
        self.addCleanup(setattr, core, "TURN_180_TIMEOUT_MS", core.TURN_180_TIMEOUT_MS)
        # Route-flow tests: an always-green IR light starts upper rounds at once.
        self.addCleanup(setattr, pc, "USE_IR_TRAFFIC_LIGHT", pc.USE_IR_TRAFFIC_LIGHT)
        pc.USE_IR_TRAFFIC_LIGHT = True

    def test_red_led_while_carrying_north_box_then_off_after_dropoff(self):
        rig = PolarityMissionRig("NNSS")
        rig.begin_current()
        self.assertIsNone(rig.mission.leds.carrying)
        rig.visit_first_pickup("COUNT_LOADING")
        self.assertEqual(rig.mission.leds.carrying, "N")
        loading_and_home(rig)
        self.assertIsNone(rig.mission.leds.carrying)

    def test_b_lower_to_au1_drives_through_staggered_box_exit_then_turns(self):
        # Order: A lower -> B lower -> A upper. A upper starts from the home pivot.
        rig = PolarityMissionRig("NSNS")
        rig.begin_current()
        rig.visit_first_pickup("COUNT_LOADING")
        self.assertIsNone(loading_and_home(rig))
        self.assertEqual(rig.mission.round_index, 1)
        self.assertEqual(rig.controller.profile["name"], "B lower")
        rig.begin_current()
        rig.visit_first_pickup("COUNT_LOADING")
        self.assertIsNone(loading_and_home(rig))
        self.assertEqual(rig.mission.state, "RESET_HOME")
        rig.feed("1100", (pc.HOME_RAMP_ADVANCE_MS + core.PIVOT_STOP_MS) // core.POLL_MS)
        rig.feed("0000", (core.PIVOT_MIN_MS + core.PIVOT_DARK_MS) // core.POLL_MS + 2)

        self.assertEqual(rig.mission.reverse_drive.last, (0.55, -0.55))  # B side: pivot RIGHT.
        servo_commands = list(rig.servo)
        rig.feed("1100", core.PIVOT_CONFIRMATIONS)
        if pc.HOME_RESET_EXTRA_TURN_MS:
            self.assertEqual(rig.mission.round_index, 1)  # Still turning past the line.
            rig.feed("1100", pc.HOME_RESET_EXTRA_TURN_MS // core.POLL_MS + 2)
        self.assertEqual(rig.mission.round_index, pc.FROM_RAMP_ROUNDS[0])
        self.assertEqual(rig.controller.stage, "AU1_LOCK")
        self.assertEqual(rig.command, (pc.RAMP_CLIMB_DUTY,) * 2)  # Full power up the ramp.
        self.assertEqual(rig.servo, servo_commands)

        started = rig.now
        for _ in range(4):
            rig.row("LEFT")
            self.assertIsNone(rig.controller.action)
        rig.until(lambda: rig.diff_ms(rig.now, started) >= 4950)
        rig.feed("1111", 10)  # A crossing spanning the deadline must clear first.
        self.assertEqual(rig.controller.stage, "COUNT_FIRST")
        self.assertIsNone(rig.controller.action)
        rig.feed("1100", core.SIDE_CONFIRMATIONS)
        rig.feed("1111", core.SIDE_CONFIRMATIONS - 1)
        self.assertIsNone(rig.controller.action)
        rig.feed("1111")
        self.assertEqual(rig.controller.action.pivot.side, "LEFT")
        rig.pivot_to("SPUR_IN")
        self.assertEqual(rig.controller.slots[rig.controller.bay - 1], "A1U")
        rig.line_end()
        self.assertTrue(rig.controller.pickup_commanded)
        self.assertIn("Pick NORTH at A1U -> Loading 2", rig.messages)

    def replay_four_rounds(self, polarities, destinations, return_stages):
        rig = PolarityMissionRig(polarities)
        for index, (destination, stage) in enumerate(zip(destinations, return_stages)):
            c = rig.controller
            if index in pc.FROM_RAMP_ROUNDS:
                self.assertEqual(c.stage, "AU1_LOCK")
            rig.begin_current()
            if destination is None:
                for bay in range(1, 7 if not c.upper else 6):
                    rig.visit(bay)
                if c.upper:
                    # Empty upper rack: reverse to the centre line, then turn to the ramp.
                    rig.line_end()
                    rig.until(lambda: c.action is not None and "AU REVERSE" in c.action.label)
                    rig.feed("1111", core.MARKER_CONFIRMATIONS)
                    rig.until(lambda: "PIVOT" in c.action.label)  # After the 0.6 s advance.
                    rig.exit_pivot_to("COUNT_DOWN_ROWS")
                self.assertFalse(c.pickup_commanded)
            else:
                rig.visit_first_pickup(stage)
                self.assertEqual(c.destination, destination)
                self.assertIn(destination, rig.mission.free[c.delivery_side])

            if stage == "TO_CROSS_CORNER":
                rig.feed("1100", pc.CORNER_SIDE_QUIET_MS // core.POLL_MS + 2)  # Quiet before the corner.
                rig.feed("0010" if c.home_corner == "LEFT" else "0001", core.SIDE_CONFIRMATIONS)
                rig.pivot_to("TO_OUTER_CORNER")
                result = finish_from_outer_corner(rig)
            else:
                result = loading_and_home(rig)

            self.assertEqual(c.dropoff_commanded, destination is not None)
            if destination is not None:
                self.assertNotIn(destination, rig.mission.free[c.delivery_side])
                self.assertIn("Pivoting %s into %s" % (
                    c.outer_inward if stage != "COUNT_LOADING" else c.unload_side,
                    destination), rig.messages)
            self.assertEqual(rig.mission.completed_rounds, index + 1)
            if index < 3:
                self.assertIsNone(result)
                if rig.mission.round_index == index:
                    rig.reset_to_next()
        self.assertEqual(rig.command, (0, 0))
        self.assertEqual([line for line in rig.messages if line.startswith("Dropoff sequence complete")],
                         ["Dropoff sequence complete at " + area for area in destinations if area])
        return rig, result

    def test_all_balanced_polarity_orders_fill_four_distinct_loading_areas(self):
        # Rounds: A lower, B lower, A upper, B upper (usual areas 1, 3, 2, 4).
        racks = (("A", False, 1), ("B", False, 3), ("A", True, 2), ("B", True, 4))
        for order in ("NNSS", "NSNS", "NSSN", "SNNS", "SNSN", "SSNN"):
            with self.subTest(polarities=order):
                free = {"A": [1, 2], "B": [3, 4]}
                loadings, stages = [], []
                for (rack, upper, usual), polarity in zip(racks, order):
                    side = "A" if polarity == "N" else "B"
                    area = usual if usual in free[side] else free[side][0]
                    free[side].remove(area)
                    loadings.append(area)
                    if upper:
                        stages.append("TO_RAMP_BASE")  # Turns at the first crossing.
                    elif side != rack:
                        stages.append("TO_CROSS_CORNER")
                    else:
                        stages.append("COUNT_LOADING")
                rig, result = self.replay_four_rounds(
                    order, tuple("Loading %d" % area for area in loadings), stages)
                self.assertEqual(rig.mission.free, {"A": [], "B": []})
                self.assertEqual(rig.mission.state, "DONE")
                self.assertIn("All four loading areas", result)

    def test_four_boxes_of_one_polarity_fill_both_sides(self):
        for polarity, areas, first_two in (
                ("S", (3, 4, 2, 1), ("TO_CROSS_CORNER", "COUNT_LOADING")),
                ("N", (1, 2, 3, 4), ("COUNT_LOADING", "TO_CROSS_CORNER"))):
            with self.subTest(polarity=polarity):
                rig, result = self.replay_four_rounds(
                    polarity * 4, tuple("Loading %d" % n for n in areas),
                    first_two + ("TO_RAMP_BASE", "TO_RAMP_BASE"))
                self.assertEqual(rig.mission.free, {"A": [], "B": []})
                self.assertIn("All four loading areas", result)

    def test_four_rounds_without_a_fourth_drop_report_incomplete(self):
        # A lower N -> 1, B lower S -> 3, A upper S -> 4, B upper empty.
        rig, result = self.replay_four_rounds(
            ("N", "S", "S", None), ("Loading 1", "Loading 3", "Loading 4", None),
            ("COUNT_LOADING", "COUNT_LOADING", "TO_RAMP_BASE", "TO_RAMP_BASE"))
        self.assertEqual(rig.mission.state, "STOPPED")
        self.assertFalse(rig.mission.route_complete)
        self.assertEqual(rig.mission.free, {"A": ["Loading 2"], "B": []})
        self.assertIn("Loading 2", result)

    def test_home_reset_turns_from_the_side_the_round_finished_on(self):
        rig = RouteRig(pc.a_upper_test)
        mission = pc.PolarityMission(rig, rig, rig, rig.messages.append,
                                     hall=pc.HallSensor(FakeADC(1.9)), light=GreenLight(True), leds=FakeLeds())
        mission.start((1, 1, 1, 1))
        self.assertAlmostEqual(mission.hall.baseline, 1.9, places=3)
        self.assertEqual(mission.reverse_drive.last, mission.current.reverse_drive.last)
        mission.current.rack = "B"  # Pretend round 1 delivered on the right side.
        mission.current.route_complete = True
        mission.current.terminal = "done"
        mission.step((1, 1, 0, 1))
        self.assertEqual(mission.state, "RESET_HOME")
        self.assertIn("RIGHT", mission.reset.label)


if __name__ == "__main__":
    unittest.main()
