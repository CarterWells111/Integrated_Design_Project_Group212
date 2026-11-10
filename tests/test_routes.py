"""Route coverage and checkpoint behavior with synthetic poses only."""

import unittest

from config import MissionPlan
from drivers.simulated import SimulatedMotion
from interfaces import ARRIVED, NORTH, RUNNING, SOUTH
from navigation import EventNavigation
from routes import build_mission_routes
from tools.simulate import ManualClock


def plan_for(pickups, max_deliveries):
    destinations = {}
    for pickup in pickups:
        destinations[pickup, NORTH] = pickup + "_north"
        destinations[pickup, SOUTH] = pickup + "_south"
    return MissionPlan(pickups, destinations, "home", max_deliveries)


def marker_legs(pairs):
    return {(source, target): [("MARKER", target)] for source, target in pairs}


class MissionRouteTests(unittest.TestCase):
    def test_coverage_with_one_delivery_quota_includes_returns_and_skips(self):
        plan = plan_for(("p1", "p2"), 1)
        required = {
            ("home", "p1"), ("p1", "p2"), ("p2", "home"),
            ("p1", "p1_north"), ("p1", "p1_south"),
            ("p2", "p2_north"), ("p2", "p2_south"),
            ("p1_north", "home"), ("p1_south", "home"),
            ("p2_north", "home"), ("p2_south", "home"),
        }
        routes = build_mission_routes(plan, marker_legs(required))
        self.assertEqual(set(routes), required)

    def test_same_depot_can_lead_to_home_or_another_pickup(self):
        plan = plan_for(("p1", "p2", "p3"), 2)
        required = {
            ("home", "p1"), ("p1", "p2"), ("p2", "p3"), ("p3", "home"),
            ("p1", "p1_north"), ("p1", "p1_south"),
            ("p2", "p2_north"), ("p2", "p2_south"),
            ("p3", "p3_north"), ("p3", "p3_south"),
            ("p1_north", "p2"), ("p1_south", "p2"),
            ("p2_north", "p3"), ("p2_south", "p3"),
            ("p2_north", "home"), ("p2_south", "home"),
            ("p3_north", "home"), ("p3_south", "home"),
        }
        routes = build_mission_routes(plan, marker_legs(required))
        self.assertEqual(set(routes), required)

    def test_empty_plan_and_same_pose_transitions_need_no_legs(self):
        self.assertEqual(build_mission_routes(plan_for((), 1), {}), {})
        plan = MissionPlan(("home",), {("home", NORTH): "home", ("home", SOUTH): "home"},
                           "home", max_deliveries=1)
        self.assertEqual(build_mission_routes(plan, {}), {})

    def test_prefers_fewer_directed_legs_then_uses_pose_ids_to_break_ties(self):
        plan = MissionPlan(("pickup",), {("pickup", NORTH): "pickup",
                                         ("pickup", SOUTH): "pickup"}, "home")
        legs = marker_legs([
            ("home", "d"), ("d", "pickup"),
            ("home", "b"), ("b", "pickup"),
            ("home", "a"), ("a", "c"), ("c", "pickup"), ("c", "a"),
            ("pickup", "home"),
        ])
        legs["b", "pickup"] = [["MANEUVER", "UTURN"], ["MARKER", "pickup"]]
        route = build_mission_routes(plan, legs)["home", "pickup"]
        self.assertEqual(route, (("MARKER", "b"), ("MANEUVER", "UTURN"), ("MARKER", "pickup")))
        legs["b", "pickup"][1][1] = "changed"
        self.assertEqual(route[-1], ("MARKER", "pickup"))

        legs["home", "pickup"] = [["JUNCTION", "LEFT"], ["MARKER", "pickup"]]
        route = build_mission_routes(plan, legs)["home", "pickup"]
        self.assertEqual(route, (("JUNCTION", "LEFT"), ("MARKER", "pickup")))

    def test_missing_directed_return_from_either_depot_rejects_plan(self):
        plan = plan_for(("pickup",), 1)
        legs = marker_legs([
            ("home", "pickup"), ("pickup", "home"),
            ("pickup", "pickup_north"), ("pickup_north", "home"),
            ("pickup", "pickup_south"), ("home", "pickup_south"),
        ])
        with self.assertRaisesRegex(ValueError, "pickup_south to home"):
            build_mission_routes(plan, legs)

    def test_bad_leg_config_rejected_even_if_mission_never_uses_it(self):
        plan = plan_for((), 1)
        for pair in ("invalid", ("a",), ("a", "b", "c"), ("", "b"), ("a", 1)):
            with self.subTest(pair=pair), self.assertRaises(ValueError):
                build_mission_routes(plan, {pair: (("MARKER", "b"),)})
        for steps in (None, (), (("MARKER",),), (("MARKER", ""),),
                      (("JUNCTION", "UTURN"), ("MARKER", "b")), (("JUNCTION", "LEFT"),)):
            with self.subTest(steps=steps), self.assertRaises(ValueError):
                build_mission_routes(plan, {("a", "b"): steps})

    def test_compiled_checkpoint_stops_motion_and_continues_toward_destination(self):
        plan = MissionPlan(("pickup",), {("pickup", NORTH): "pickup",
                                         ("pickup", SOUTH): "pickup"}, "home")
        legs = marker_legs([("home", "waypoint"), ("waypoint", "pickup"), ("pickup", "home")])
        frames = [{"line_visible": True, "marker": marker} for marker in (
            None, None, "waypoint", "waypoint", None, None, "pickup", "pickup",
        )]
        motion = SimulatedMotion(frames)
        nav = EventNavigation(build_mission_routes(plan, legs), motion, ManualClock(), "home")
        nav.start("pickup")
        for _ in range(4):
            self.assertEqual(nav.update(), RUNNING)
        self.assertEqual(nav.location, "home")
        self.assertGreaterEqual(motion.stops, 2)
        for _ in range(3):
            self.assertEqual(nav.update(), RUNNING)
        self.assertEqual(nav.update(), ARRIVED)
        self.assertEqual(nav.location, "pickup")


if __name__ == "__main__":
    unittest.main()
