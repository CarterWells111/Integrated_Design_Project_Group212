"""Run a deterministic synthetic mission on a laptop, without dependencies."""

from config import Limits, MissionPlan
from drivers.simulated import SimulatedCargo, SimulatedIndicators, SimulatedNavigation
from interfaces import EMPTY, NORTH, SOUTH, UNKNOWN
from mission import Mission


class ManualClock:
    def __init__(self, value=0):
        self.value = value

    def now_ms(self):
        return self.value

    def diff_ms(self, newer, older):
        return newer - older

    def advance(self, duration):
        self.value += duration

    def sleep_ms(self, duration):
        self.advance(duration)


def simulate(scenario="normal"):
    readings = {
        "normal": (NORTH, SOUTH),
        "empty": (EMPTY, SOUTH),
        "unknown": (UNKNOWN, UNKNOWN, UNKNOWN, SOUTH),
        "stop": (NORTH, SOUTH),
        "timeout": (NORTH, SOUTH),
    }
    if scenario not in readings:
        raise ValueError("unknown simulation scenario")
    plan = MissionPlan(
        ("demo_lower_pickup", "demo_upper_pickup"),
        {
            ("demo_lower_pickup", NORTH): "demo_lower_left",
            ("demo_lower_pickup", SOUTH): "demo_lower_right",
            ("demo_upper_pickup", NORTH): "demo_upper_left",
            ("demo_upper_pickup", SOUTH): "demo_upper_right",
        },
        "demo_home",
    )
    clock = ManualClock()
    nav = SimulatedNavigation(travel_ticks=100 if scenario == "timeout" else 2)
    cargo = SimulatedCargo(readings[scenario])
    limits = Limits(navigation_timeout_ms=40) if scenario == "timeout" else Limits()
    mission = Mission(nav, cargo, SimulatedIndicators(), clock, plan, limits)
    print("SIMULATION ONLY: synthetic targets, readings and completion signals.")
    previous = None
    for tick in range(500):
        mission.tick(start=(tick == 0), stop=(scenario == "stop" and tick == 5))
        if mission.state != previous:
            print("t=%d state=%s" % (clock.now_ms(), mission.state))
            previous = mission.state
        if mission.is_terminal():
            break
        clock.advance(20)
    else:
        mission.stop()
        raise RuntimeError("simulation exceeded its tick budget")
    print("state=%s deliveries=%d" % (mission.state, mission.delivery_count))
    print("targets=" + " -> ".join(nav.targets))
    if mission.error:
        print("error=" + mission.error)
    return mission


def main():
    # argparse is desktop-only and never imported by the robot-facing core.
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", default="normal",
                        choices=("normal", "empty", "unknown", "stop", "timeout"))
    args = parser.parse_args()
    result = simulate(args.scenario)
    return 1 if result.state == Mission.FAULT else 0


if __name__ == "__main__":
    raise SystemExit(main())
