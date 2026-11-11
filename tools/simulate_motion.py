"""Run integrated motion and cargo with synthetic sensor data and wheel outputs."""

from config import Limits
from interfaces import NORTH, SOUTH
from main import run
from mission import Mission
from motion import LineCalibration, LineMotion, SpeedProfile
from navigation import EventNavigation
from routes import build_mission_routes
from tools.simulate_cargo import build_demo as build_cargo_demo


BACKGROUND = (100, 900, 100, 900, 100)
LINE = (900, 100, 900, 100, 900)
CENTER = (0, 0, 1, 0, 0)
LEFT = (0, 1, 0, 0, 0)
RIGHT = (0, 0, 0, 1, 0)
JUNCTION = (1, 1, 1, 1, 1)
FLOOR = (0, 0, 0, 0, 0)
PAYLOAD_FAILURES = ("payload_lost", "payload_lost_at_depot", "payload_feedback_unavailable")
SCENARIOS = ("normal", "empty", "transient_loss", "lost_line", "stalled_turn",
             "parking_unconfirmed", "blocked", "stop", "run_timeout") + PAYLOAD_FAILURES


def frame(pattern=CENTER, **feedback):
    result = {"line": tuple(line if bit else floor
                            for bit, floor, line in zip(pattern, BACKGROUND, LINE)),
              "blocked": False, "ramp": False}
    result.update(feedback)
    return result


class RecordingDrive:
    def __init__(self):
        self.current = (0, 0)
        self.commands = []

    def write(self, left, right):
        self.current = (left, right)
        self.commands.append(self.current)

    def stop(self):
        self.write(0, 0)


class TrackPlayback:
    """Supply raw observations. Wheel commands stand in for coast/stop feedback."""

    def __init__(self, frames, drive, cargo, fallback):
        self.frames = iter(frames)
        self.drive = drive
        self.cargo = cargo
        self.fallback = fallback

    def sample(self):
        raw = next(self.frames, self.fallback)
        if raw is None:
            raise RuntimeError("synthetic track ended before the mission arrived")
        result = dict(raw)
        result.setdefault("stationary", self.drive.current == (0, 0))
        result["loaded"] = self.cargo.holding
        return result


class PayloadFeedback:
    """Inject one synthetic feedback failure at a defined travel boundary."""

    def __init__(self, mission, drive, scenario, second_depot):
        self.normal = mission.cargo.verifier.inputs
        self.mission = mission
        self.drive = drive
        self.scenario = scenario
        self.second_depot = second_depot
        self.commands_at_failure = None

    def secured(self):
        if self.commands_at_failure is None and self.mission.state == Mission.GO_TO_DEPOT:
            if self.scenario == "payload_lost_at_depot":
                # The depot pose becomes current on ARRIVED, before DROP starts.
                failed = self.mission.navigation.location == self.second_depot
            else:
                failed = self.mission.delivery_count == 0 and self.drive.current != (0, 0)
            if failed:
                self.commands_at_failure = len(self.drive.commands)
        if self.commands_at_failure is not None:
            return None if self.scenario == "payload_feedback_unavailable" else False
        return self.normal.secured()


class DemoButtons:
    def __init__(self, drive, stop_on_turn):
        self.drive = drive
        self.stop_on_turn = stop_on_turn
        self.first = True

    def read(self):
        start = self.first
        self.first = False
        left, right = self.drive.current
        return start, self.stop_on_turn and left * right < 0


def _leg_frames(direction, target, home, straight_samples, ramp=False):
    if direction == "UTURN":
        yield frame()
    else:
        for index in range(straight_samples):
            yield frame(RIGHT if index % 2 else LEFT, ramp=ramp)
        yield frame(JUNCTION, ramp=ramp)
        yield frame(JUNCTION, ramp=ramp)
    yield frame(JUNCTION if direction != "UTURN" else CENTER, ramp=ramp)
    if direction == "STRAIGHT":
        for _ in range(3):
            yield frame(ramp=ramp)
    else:
        yield frame(FLOOR, ramp=ramp)
        for _ in range(3):
            yield frame(turn_exit=direction, ramp=ramp)
    for _ in range(straight_samples):
        yield frame(ramp=ramp)
    yield frame(station=target)
    if target == home:
        # Seeing the start box while still partly outside cannot finish return.
        yield frame(station=home, aligned=True, parked=False)
    for _ in range(3):
        yield frame(station=target, aligned=True, parked=(target == home))


def run_demo(scenario="normal", straight_samples=6, verbose=True):
    if scenario not in SCENARIOS or straight_samples < 2:
        raise ValueError("select a scenario and at least two straight samples")
    empty = scenario == "empty"
    mission, clock, _, _ = build_cargo_demo("empty" if empty else "normal")
    plan = mission.plan
    low, high = plan.pickups
    home = plan.home
    low_n, low_s = (plan.depot_for(low, pole) for pole in (NORTH, SOUTH))
    high_n, high_s = (plan.depot_for(high, pole) for pole in (NORTH, SOUTH))
    directions = {(home, low): "LEFT", (low, low_n): "RIGHT", (low, low_s): "LEFT",
                  (low, high): "STRAIGHT", (low_n, high): "STRAIGHT", (low_s, high): "STRAIGHT",
                  (high, high_n): "LEFT", (high, high_s): "RIGHT", (high, home): "UTURN",
                  (high_n, home): "UTURN", (high_s, home): "UTURN"}
    legs = {pair: (("MANEUVER" if direction == "UTURN" else "JUNCTION", direction),
                   ("MARKER", pair[1])) for pair, direction in directions.items()}
    pairs = [(home, low), (low, high)] if empty else [(home, low), (low, low_n), (low_n, high)]
    pairs.extend(((high, high_s), (high_s, home)))
    frames = []
    for pair in pairs:
        frames.extend(_leg_frames(directions[pair], pair[1], home, straight_samples,
                                  ramp=pair == (high, high_s)))
    fallback = None
    if scenario == "transient_loss":
        frames[2:2] = [frame(FLOOR)] * 2
    elif scenario in ("lost_line", "blocked"):
        frames = frames[:2]
        fallback = frame(FLOOR) if scenario == "lost_line" else frame(blocked=True)
    elif scenario == "stalled_turn":
        frames = frames[:straight_samples + 3]
        fallback = frame(FLOOR)
    elif scenario == "parking_unconfirmed":
        frames = frames[:-3]
        fallback = frame(station=home, aligned=True, parked=False)
    elif scenario == "run_timeout":
        frames = []
        fallback = frame()
        # Exercise the existing five-minute guard with a valid line throughout.
        mission.limits = Limits(navigation_timeout_ms=310000)

    drive = RecordingDrive()
    inputs = TrackPlayback(frames, drive, mission.cargo, fallback)
    calibration = LineCalibration((-1, -0.5, 0, 0.5, 1), BACKGROUND, LINE, 0.5)
    profiles = {(False, False): SpeedProfile(0.55, 0.42, 0.75),
                (True, False): SpeedProfile(0.42, 0.33, 0.62),
                (False, True): SpeedProfile(0.50, 0.38, 0.65),
                (True, True): SpeedProfile(0.35, 0.27, 0.50)}
    motion = LineMotion(inputs, drive, calibration, (LEFT, CENTER, RIGHT),
                        {JUNCTION: ("LEFT", "STRAIGHT", "RIGHT")}, profiles,
                        steer_gain=0.30, center_tolerance=0.1, approach_power=0.24,
                        turn_confirmations=2, home_marker=home, uturn_direction="LEFT")
    mission.navigation = EventNavigation(build_mission_routes(plan, legs), motion, clock, home,
                                         step_timeout_ms=310000 if scenario == "run_timeout" else 4000,
                                         turn_timeout_ms=500)
    if scenario in PAYLOAD_FAILURES:
        mission.cargo.verifier.inputs = PayloadFeedback(mission, drive, scenario, high_s)
    run(mission, DemoButtons(drive, scenario == "stop"), clock, poll_ms=20)
    if verbose:
        print("SIMULATION ONLY: synthetic track, terrain, turn and parking feedback.")
        print("scenario=%s state=%s deliveries=%d location=%s wheels=%s elapsed_ms=%d" %
              (scenario, mission.state, mission.delivery_count, mission.navigation.location,
               drive.current, clock.now_ms()))
        if mission.error:
            print("error=" + (mission.navigation.error or mission.error))
    return mission, drive, clock


def main():
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=SCENARIOS, default="normal")
    parser.add_argument("--straight-samples", type=int, default=6)
    args = parser.parse_args()
    mission, _, _ = run_demo(args.scenario, args.straight_samples)
    return 1 if mission.state == Mission.FAULT else 0


if __name__ == "__main__":
    raise SystemExit(main())
