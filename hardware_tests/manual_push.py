"""Read live digital line sensors and print the commands for a hand-pushed car."""

from drivers.motion_ports import DigitalMotionInputs
from line_test_1116.route import FINISH, HOME_MARKER, LOADING_MARKER, RACK_MARKER, ROUTES, START
from line_test_1116.runner import LineTestMission
from line_test_1116.track_motion import LineTestMotion
from motion import FourSensorCalibration, SpeedProfile
from navigation import EventNavigation
from runtime import run as run_mission


# Starting patterns for the digital bench check. Verify them on the track.
TRACK_PATTERNS = ((1, 1, 0, 0), (1, 0, 0, 0), (0, 1, 0, 0),
                  (1, 0, 1, 0), (1, 0, 0, 1))
JUNCTION_PATTERNS = {
    (0, 1, 1, 0): ("LEFT",),
    (1, 1, 1, 0): ("LEFT", "STRAIGHT"),
    (0, 1, 0, 1): ("RIGHT",),
    (1, 1, 0, 1): ("RIGHT", "STRAIGHT"),
    (0, 1, 1, 1): ("LEFT", "RIGHT"),
}
STEP_MS = 20
HELP = ("start = parked at start, facing right | s = stationary | m = moving\n"
        "left/right/uturn = confirmed turn exit | rack/loading = aligned at station\n"
        "approach = aligned approaching home | home = fully parked | q = stop\n"
        "Repeat a confirmed exit or station label while holding the pose. Prefix with m if moving.")


class _StepClock:
    def __init__(self):
        self.elapsed = 0

    def now_ms(self):
        return self.elapsed

    def diff_ms(self, newer, older):
        return newer - older

    def sleep_ms(self, duration):
        self.elapsed += duration


def _action(left, right):
    if left == right:
        if left == 0:
            return "STOP / HOLD"
        return "PUSH STRAIGHT" if left > 0 else "PUSH BACK"
    if left * right < 0:
        return "PIVOT LEFT" if left < right else "PIVOT RIGHT"
    return "STEER LEFT" if left < right else "STEER RIGHT"


class _Console:
    def __init__(self, read_line, output, pulse=None):
        self.read_line = read_line
        self.output = output
        self.state = "WAIT_FOR_START"
        self.line = None
        self.wheels = (0, 0)
        self.feedback = {}
        self.pulse = pulse

    def report(self):
        if self.line is not None:
            left, right = self.wheels
            self.output("%s | Front/Rear/Left/Right=%s | Left=%+.3f Right=%+.3f | %s" % (
                self.state, "".join(str(bit) for bit in self.line), left, right,
                _action(left, right)))
            self.line = None

    def read(self):
        self.report()
        while True:
            command = self.read_line("> ").strip().lower()
            if command == "p" and self.pulse is not None:
                left, right = self.pulse(*self.wheels)
                self.stop()
                self.output("Pulse applied | Left=%+.3f Right=%+.3f | STOP" % (left, right))
                continue
            words = command.split()
            moving = bool(words and words[0] == "m")
            if moving:
                words = words[1:]
            label = words[0] if words else ""
            if len(words) <= 1 and label in ("", "s", "start", "left", "right", "uturn",
                                             "rack", "loading", "approach", "home", "q"):
                break
            self.output(HELP)
        station = {"start": HOME_MARKER, "rack": RACK_MARKER, "loading": LOADING_MARKER,
                   "approach": HOME_MARKER, "home": HOME_MARKER}.get(label)
        self.feedback = {"stationary": not moving, "blocked": False, "loaded": False,
                         "ramp": False, "station": station, "aligned": station is not None,
                         "parked": label in ("start", "home"),
                         "turn_exit": label.upper() if label in ("left", "right", "uturn") else None}
        return label == "start", label == "q"

    def sample(self):
        return self.feedback

    def write(self, left, right):
        self.wheels = (left, right)

    def stop(self):
        self.write(0, 0)

    def set_state(self, state, polarity):
        self.state = state
        if state in ("PICK", "DROP"):
            self.output(state + " confirmed. Hold the car and enter s to continue.")

    def update(self):
        pass


class _ConsoleInputs(DigitalMotionInputs):
    def sample(self):
        frame = super().sample()
        self._feedback.line = frame["line"]
        return frame


def run_with_pins(pins, *, read_line=input, output=print, pulse=None):
    """Run the line-test controller with operator feedback."""
    console = _Console(read_line, output, pulse)
    clock = _StepClock()
    profile = SpeedProfile(0.35, 0.30, 0.50)
    profiles = {(loaded, ramp): profile for loaded in (False, True) for ramp in (False, True)}
    motion = LineTestMotion(
        _ConsoleInputs(pins, console), console, FourSensorCalibration((0,) * 4, (1,) * 4, (0.5,) * 4),
        TRACK_PATTERNS, JUNCTION_PATTERNS, profiles, clock=clock, home_marker=HOME_MARKER,
        steer_gain=0.30, center_tolerance=0.10, approach_power=0.24, turn_confirmations=2,
        uturn_direction="LEFT", search_settings={"power": 0.12, "pulse_ms": 80,
                                                "timeout_ms": 360, "max_pulses": 3,
                                                "confirmations": 2})
    def start_ready():
        frame = motion.observe()
        if frame["marker"] != HOME_MARKER or not frame["stationary"]:
            return False
        motion.begin_departure()
        return True

    navigation = EventNavigation(ROUTES, motion, clock, START, parking_target=FINISH)
    mission = LineTestMission(navigation, console, clock, start_ready,
                              pickup_pause_ms=STEP_MS, unload_pause_ms=STEP_MS)
    output(HELP)
    if pulse is not None:
        output("p = apply the displayed wheel command for up to 150 ms, then stop")
    run_mission(mission, console, clock, poll_ms=STEP_MS)
    console.report()
    output("Result: %s | Left=+0.000 Right=+0.000 | %s" % (mission.state, mission.error or "STOP"))
    return mission


def _pulse_drive(drive, sleep_ms, left, right):
    """Apply one bounded pulse, preserving the differential wheel ratio."""
    peak = max(abs(left), abs(right))
    if peak > 0.20:
        scale = 0.20 / peak
        left, right = left * scale, right * scale
    try:
        if peak:
            drive.write(left, right)
            sleep_ms(150)
    finally:
        drive.stop()
    return left, right


def run(sensor_gpios, *, pulse=None):
    """Start from the Pico REPL with four GPIO numbers in front, rear, left, right order."""
    gpios = tuple(sensor_gpios)
    if len(gpios) != 4 or any(type(gpio) is not int or gpio < 0 for gpio in gpios) or len(set(gpios)) != 4:
        raise ValueError("provide four distinct verified GPIO numbers")
    from machine import Pin
    return run_with_pins(tuple(Pin(gpio, Pin.IN) for gpio in gpios), pulse=pulse)
