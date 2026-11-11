"""Replay four synthetic line channels and feedback through the 11/16 test."""

from itertools import chain

from drivers.simulated import SimulatedIndicators
from interfaces import ARRIVED
from line_test_1116.route import FINISH, HOME_MARKER, LOADING_MARKER, RACK_MARKER, ROUTES, START
from line_test_1116.runner import LineTestMission
from line_test_1116.track_motion import ALL_HIGH, CENTER, REAR_ONLY, LineTestMotion
from main import run
from motion import FourSensorCalibration, SpeedProfile
from navigation import EventNavigation
from tools.simulate import ManualClock
from tools.simulate_motion import DemoButtons, RecordingDrive


# Synthetic readings and patterns in front, rear, left, right order.
BACKGROUND = (1000, 55000, 2000, 53000)
WHITE = (52000, 2000, 61000, 8000)
THRESHOLDS = (0.55, 0.50, 0.48, 0.52)
FLOOR = (0, 0, 0, 0)
FRONT_ONLY = (1, 0, 0, 0)
LEFT = (1, 0, 1, 0)
RIGHT = (1, 0, 0, 1)
LEFT_ELBOW = (0, 1, 1, 0)
LEFT_THROUGH = (1, 1, 1, 0)
RIGHT_ELBOW = (0, 1, 0, 1)
RIGHT_THROUGH = (1, 1, 0, 1)
T_MERGE = (0, 1, 1, 1)
JUNCTION_PATTERNS = {
    LEFT_ELBOW: ("LEFT",), LEFT_THROUGH: ("LEFT", "STRAIGHT"),
    RIGHT_ELBOW: ("RIGHT",), RIGHT_THROUGH: ("RIGHT", "STRAIGHT"),
    T_MERGE: ("LEFT", "RIGHT"),
}
SCENARIOS = ("normal", "wrong_junction", "lost_line", "uturn_unconfirmed",
             "parking_unconfirmed", "stop", "start_unready", "noisy_branch",
             "corner_probe", "overshoot", "alignment_failed", "stop_during_search")
SEARCH_SETTINGS = {"power": 0.12, "pulse_ms": 80, "timeout_ms": 360,
                   "max_pulses": 3, "confirmations": 2}


def frame(pattern=CENTER, **feedback):
    sample = {"line": tuple(white if bit else floor
                            for bit, floor, white in zip(pattern, BACKGROUND, WHITE)),
              "blocked": False, "ramp": False}
    sample.update(feedback)
    return sample


class LinePlayback:
    def __init__(self, frames, drive, fallback):
        self.frames = iter(frames)
        self.drive = drive
        self.fallback = fallback
        self.last = None

    def sample(self):
        raw = next(self.frames, self.fallback)
        if raw is None:
            raise RuntimeError("synthetic track ended before the line test finished")
        self.last = dict(raw)
        self.last.setdefault("stationary", self.drive.current == (0, 0))
        self.last["loaded"] = False
        return self.last


class RecordingMotion(LineTestMotion):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.turns = []

    def begin_turn(self, direction):
        super().begin_turn(direction)
        self.turns.append(direction)


class RecordingNavigation(EventNavigation):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.departures = []
        self.arrivals = []

    def start(self, target):
        super().start(target)
        self.departures.append((target, self.clock.now_ms(), len(self.motion.drive.commands)))

    def update(self):
        status = super().update()
        if status == ARRIVED:
            sample = self.motion.inputs.last
            self.arrivals.append((self.location, self.clock.now_ms(), len(self.motion.drive.commands),
                                  sample["stationary"], sample.get("parked", False)))
        return status


class SearchStopButtons(DemoButtons):
    def read(self):
        start, stop = super().read()
        return start, stop or all(command < 0 for command in self.drive.current)


def _straight_frames():
    yield frame(LEFT)
    yield frame()
    yield frame()


def _turn_frames(direction, pattern=None, *, probe=False, overshoot=False, missing=False):
    if pattern is None:
        # The first observation starts an explicit U-turn at a station.
        yield frame()
        yield frame()
    else:
        yield from _straight_frames()
        if probe:
            yield frame(REAR_ONLY)
            yield frame(REAR_ONLY)
        for _ in range(2):
            yield frame(pattern)
        if direction == "STRAIGHT":
            yield frame(pattern)
        else:
            if overshoot:
                yield frame(stationary=False)
                yield frame()
                if missing:
                    return
                yield frame(pattern, stationary=False)
            for _ in range(SEARCH_SETTINGS["confirmations"]):
                yield frame(pattern)
    if direction == "STRAIGHT":
        for _ in range(3):
            yield frame()
    else:
        yield frame(FLOOR)
        for _ in range(3):
            yield frame(turn_exit=direction)


def _arrival_frames(marker, parked=False):
    yield from _straight_frames()
    yield frame(station=marker)
    # Keep reporting motion for two aligned observations to model coast after zero.
    for _ in range(2):
        yield frame(station=marker, aligned=True, parked=parked, stationary=False)
    for _ in range(2):
        yield frame(station=marker, aligned=True, parked=parked)


def _course_frames(scenario):
    if scenario == "lost_line":
        yield from _straight_frames()
        return
    # East toward SE, north past LA3, LA4, B1L and B2L, then west into B3L.
    yield from _turn_frames("LEFT", T_MERGE if scenario == "wrong_junction" else LEFT_ELBOW,
                            probe=scenario == "corner_probe")
    if scenario == "noisy_branch":
        yield from _straight_frames()
        yield frame(LEFT_THROUGH)
        yield frame()
    for index in range(4):
        yield from _turn_frames("STRAIGHT", LEFT_THROUGH)
        if scenario == "noisy_branch" and index == 0:
            # A stopped dropout and the same side pulse must not rearm counting.
            yield frame(stationary=True)
            yield frame(stationary=True)
            yield frame(LEFT_THROUGH)
            yield frame(LEFT_THROUGH)
    overshoot = scenario in ("overshoot", "alignment_failed", "stop_during_search")
    yield from _turn_frames("LEFT", LEFT_THROUGH, overshoot=overshoot,
                            missing=scenario == "alignment_failed")
    if scenario == "alignment_failed":
        return
    yield from _arrival_frames(RACK_MARKER)

    # Reverse out of B3L, merge south, pass B2L and B1L, then enter LA4.
    if scenario == "uturn_unconfirmed":
        yield frame()
        yield frame(FLOOR)
        return
    yield from _turn_frames("UTURN")
    yield from _turn_frames("RIGHT", T_MERGE)
    for _ in range(2):
        yield from _turn_frames("STRAIGHT", RIGHT_THROUGH)
    yield from _turn_frames("RIGHT", RIGHT_THROUGH, overshoot=scenario == "overshoot")
    yield from _arrival_frames(LOADING_MARKER)

    # Reverse out of LA4, merge south, pass LA3, then turn west at SE.
    yield from _turn_frames("UTURN")
    yield from _turn_frames("RIGHT", T_MERGE)
    yield from _turn_frames("STRAIGHT", RIGHT_THROUGH)
    yield from _turn_frames("RIGHT", RIGHT_ELBOW)
    yield from _straight_frames()
    # The start-box T has a usable straight continuation before full parking.
    for _ in range(3):
        yield frame(RIGHT_THROUGH, station=HOME_MARKER, aligned=True, parked=False)
    for _ in range(3):
        yield frame(station=HOME_MARKER, aligned=True, parked=False)
    if scenario != "parking_unconfirmed":
        yield from _arrival_frames(HOME_MARKER, parked=True)


def make_motion(inputs, drive, clock=None):
    calibration = FourSensorCalibration(BACKGROUND, WHITE, THRESHOLDS)
    profile = SpeedProfile(0.35, 0.30, 0.50)
    profiles = {(loaded, ramp): profile for loaded in (False, True) for ramp in (False, True)}
    return RecordingMotion(inputs, drive, calibration, (LEFT, CENTER, RIGHT, FRONT_ONLY, REAR_ONLY),
                           JUNCTION_PATTERNS, profiles, steer_gain=0.30, center_tolerance=0.1,
                           approach_power=0.24, turn_confirmations=2, home_marker=HOME_MARKER,
                           uturn_direction="LEFT", clock=ManualClock() if clock is None else clock,
                           search_settings=SEARCH_SETTINGS)


def run_demo(scenario="normal", verbose=True):
    if scenario not in SCENARIOS:
        raise ValueError("unknown line test scenario")
    fallback = None
    if scenario == "lost_line":
        fallback = frame(FLOOR)
    elif scenario == "uturn_unconfirmed":
        fallback = frame(FRONT_ONLY, turn_exit="UTURN")
    elif scenario == "parking_unconfirmed":
        fallback = frame(station=HOME_MARKER, aligned=True, parked=False)
    elif scenario == "alignment_failed":
        fallback = frame()
    clock = ManualClock()
    drive = RecordingDrive()
    inputs = LinePlayback(chain((frame(ALL_HIGH), frame(ALL_HIGH)), _course_frames(scenario)), drive, fallback)
    motion = make_motion(inputs, drive, clock)
    nav = RecordingNavigation(ROUTES, motion, clock, START, parking_target=FINISH,
                              step_timeout_ms=2000, turn_timeout_ms=500)
    def start_ready():
        if scenario == "start_unready":
            return False
        motion.begin_departure()
        return True

    mission = LineTestMission(nav, SimulatedIndicators(), clock, start_ready)
    buttons = SearchStopButtons if scenario == "stop_during_search" else DemoButtons
    run(mission, buttons(drive, stop_on_turn=scenario == "stop"), clock, poll_ms=20)
    if verbose:
        print("SIMULATION ONLY: four synthetic line channels and motion feedback.")
        print("scenario=%s state=%s location=%s wheels=%s elapsed_ms=%d" %
              (scenario, mission.state, nav.location, drive.current, clock.now_ms()))
        print("turns=" + " -> ".join(motion.turns))
        if mission.error:
            print("error=" + mission.error)
    return mission, drive, clock


def main():
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=SCENARIOS, default="normal")
    args = parser.parse_args()
    mission, _, _ = run_demo(args.scenario)
    return 1 if mission.state == mission.FAULT else 0


if __name__ == "__main__":
    raise SystemExit(main())
