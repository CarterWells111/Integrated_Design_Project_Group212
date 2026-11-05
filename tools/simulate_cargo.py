"""Exercise A's real control logic using synthetic low-level observations."""

from cargo import ActionStep, CargoController, CargoRecognizer, PackageVerifier, PolarityBands
from config import Limits, MissionPlan
from drivers.simulated import SimulatedNavigation
from indicators import AmberPolicy, BLINK, OFF, StateIndicators
from interfaces import DONE, NORTH, RUNNING, SOUTH
from mission import Mission
from tools.simulate import ManualClock


class DemoInputs:
    """Fictitious readings in arbitrary units, NOT calibration for the robot."""

    def __init__(self, samples):
        self.samples = list(samples)

    def sample(self):
        return self.samples.pop(0) if self.samples else (None, None)


class DemoActuator:
    """One synthetic acknowledgement per target; no device is controlled."""

    def __init__(self, stalled=False):
        self.commands = []
        self.stops = 0
        self.stalled = stalled
        self.target = None

    def command(self, target):
        self.commands.append(target)
        self.target = target

    def poll(self, target):
        if target != self.target:
            raise ValueError("unexpected synthetic target")
        return RUNNING if self.stalled else DONE

    def stop(self):
        self.stops += 1
        self.target = None


class DemoHeldInput:
    def __init__(self, actuator, missing=False, release_failed=False):
        self.actuator = actuator
        self.missing = missing
        self.release_failed = release_failed

    def secured(self):
        if self.missing:
            return None
        return self.release_failed or self.actuator.target == "demo_carry"


class DemoOutputs:
    def __init__(self):
        self.frames = []

    def write(self, red, green, amber):
        self.frames.append((red, green, amber))


def build_demo(scenario="normal"):
    scenarios = {
        "normal": [(True, 150)] * 2 + [(True, 850)] * 2,
        "empty": [(False, None)] * 2 + [(True, 850)] * 2,
        "noise": [(True, 500), (True, 150), (True, 150)] + [(True, 850)] * 2,
        "unknown": [(True, 500)] * 3 + [(True, 850)] * 2,
        "stop": [(True, 150)] * 2,
        "stalled": [(True, 150)] * 2,
        "no_feedback": [(True, 150)] * 2,
        "release_failed": [(True, 150)] * 2,
    }
    if scenario not in scenarios:
        raise ValueError("unknown cargo demo scenario")
    clock = ManualClock()
    actuator = DemoActuator(stalled=scenario == "stalled")
    cargo = CargoController(
        CargoRecognizer(DemoInputs(scenarios[scenario]), PolarityBands(100, 200, 800, 900)),
        actuator,
        PackageVerifier(DemoHeldInput(actuator, missing=scenario == "no_feedback",
                                      release_failed=scenario == "release_failed")),
        clock,
        [ActionStep("demo_close", 100), ActionStep("demo_carry", 100)],
        [ActionStep("demo_place", 100), ActionStep("demo_open", 100)],
        verify_timeout_ms=100, inspection_max_age_ms=50, initially_holding=False,
    )
    outputs = DemoOutputs()
    # A DEMO CHOICE ONLY. The actual amber/start-area policy remains unresolved.
    lamps = StateIndicators(outputs, clock, AmberPolicy(OFF, BLINK, OFF), 50)
    plan = MissionPlan(("demo_low", "demo_high"), {
        ("demo_low", NORTH): "demo_low_left", ("demo_low", SOUTH): "demo_low_right",
        ("demo_high", NORTH): "demo_high_left", ("demo_high", SOUTH): "demo_high_right",
    }, "demo_home")
    nav = SimulatedNavigation()
    mission = Mission(nav, cargo, lamps, clock, plan,
                      Limits(cargo_timeout_ms=500, inspect_interval_ms=20))
    return mission, clock, actuator, outputs


def run_demo(scenario="normal", verbose=True):
    mission, clock, actuator, outputs = build_demo(scenario)
    if verbose:
        print("SIMULATION ONLY: fictitious Hall bands, actuator feedback and LED policy.")
    previous = None
    for tick in range(500):
        mission.tick(start=tick == 0,
                     stop=scenario == "stop" and mission.state == Mission.PICK)
        if verbose and mission.state != previous:
            print("t=%d state=%s" % (clock.now_ms(), mission.state))
        previous = mission.state
        if mission.is_terminal():
            break
        clock.advance(20)
    else:
        mission.stop()
        raise RuntimeError("cargo demo exceeded its tick budget")
    if verbose:
        print("state=%s deliveries=%d" % (mission.state, mission.delivery_count))
        print("targets=" + " -> ".join(mission.navigation.targets))
        print("actuator=" + " -> ".join(actuator.commands))
        if mission.error:
            print("error=" + mission.error)
    return mission, actuator, outputs


def main():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", default="normal", choices=(
        "normal", "empty", "noise", "unknown", "stop", "stalled", "no_feedback",
        "release_failed"))
    args = parser.parse_args()
    result, _, _ = run_demo(args.scenario)
    return 1 if result.state == Mission.FAULT else 0


if __name__ == "__main__":
    raise SystemExit(main())
