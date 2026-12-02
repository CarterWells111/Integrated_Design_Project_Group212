"""Bundle the three additional Competition routes for direct Pico serial execution."""

import argparse
import ast

from tools.build_loading_area_test import ENTRY, ROOT, namespace, section


ROUTES = ("a_upper", "b_lower", "b_upper")


BL_AREA_ENTRY = '''
AREA_ORIGIN = "first LEFT entry"
AREA_START_MESSAGE = "Place before B1L, facing north, with only the fronts HIGH (1100)."


class LoadingAreaController(PolarityMixin, CompetitionController):
    """Enter B1L on the first stable LEFT signal and scan with the BL route."""

    _pickup_turn_target = lower.AL_PICKUP_TURN_CONTACTS

    def __init__(self, drive, clock, gripper, output=print,
                 test_pickup_bay=None, detector=None, hall=None):
        self.entry_samples = 0
        self._polarity_init(hall, {side: list(names) for side, names in SIDE_LOADINGS.items()})
        if hall is not None:
            test_pickup_bay = None
            detector = self._detect
        CompetitionController.__init__(self, drive, clock, gripper, output,
                                       test_pickup_bay, detector)

    def _at_spur_end(self, now):
        if self.hall is None:
            return CompetitionController._at_spur_end(self, now)
        return PolarityMixin._at_spur_end(self, now)

    def _begin(self, action, next_stage):
        if self.hall is None:
            return CompetitionController._begin(self, action, next_stage)
        return PolarityMixin._begin(self, action, next_stage)

    def start(self, pattern):
        self.drive.stop()
        if self.stage != "READY":
            raise ValueError("Create a new controller for another deliberate test")
        if tuple(pattern) != (1, 1, 0, 0):
            return self.stop("Start before B1L with only the two front sensors HIGH (1100); stopped")
        if self.gripper is None:
            return self.stop("A configured gripper port is required; stopped")
        if self.hall is not None:
            baseline = self.hall.calibrate()
            self.output("Hall baseline %.3f V (keep boxes away from the sensor at start)" % baseline)
        self._stage("WAIT_LEFT_ENTRY", self.clock.now_ms())
        self.output("Follow north: first stable LEFT HIGH enters B1L; no box departure or branch-3 count")
        self.output("Pickup selection: %s; close/wait, reverse/%d-contact turn, release, then home" %
                    ("Hall polarity" if self.hall is not None else
                     "detector" if self.detector is not None else
                     "none" if self.test_pickup_bay is None else self.slots[self.test_pickup_bay - 1],
                     self.pickup_turn_contacts))
        return None

    def _step(self, pattern):
        if (self.stage != "WAIT_LEFT_ENTRY" or self.terminal is not None
                or self.action is not None):
            return PolarityMixin._step(self, pattern)
        if len(pattern) != 4 or any(type(value) is not int or value not in (0, 1) for value in pattern):
            return self.stop("Invalid line sensor reading; stopped")
        now = self.clock.now_ms()
        if self.clock.diff_ms(now, self.stage_started) >= self.profile["leg_timeout_ms"]:
            return self.stop("Left-side entry not detected before timeout; stopped")
        self.entry_samples = self.entry_samples + 1 if pattern[2] else 0
        if self.entry_samples >= core.MARKER_CONFIRMATIONS:
            self.output("First LEFT entry confirmed: pivoting LEFT into B1L")
            self._begin(self._pivot("LEFT", now, bay=True), "SPUR_IN")
            return None
        return self._follow(pattern, now)


def _board_hall_sensor():
    from machine import ADC, Pin
    return HallSensor(ADC(Pin(HALL_GPIO)))
'''


AU_HALL_ENTRY = '''
START_PATTERN = (1, 1, 1, 1)


class UpperAHallTest(polarity_route(CompetitionController)):
    def __init__(self, drive, clock, gripper, output=print, hall=None, free=None):
        if hall is None:
            hall = board_hall_sensor()
        if free is None:
            free = {side: list(names) for side, names in SIDE_LOADINGS.items()}
        super().__init__(drive, clock, gripper, output, hall=hall, free=free)
        gripper.open_deg = POLARITY_GRIPPER_OPEN_DEG
        core.TURN_180_TIMEOUT_MS = POLARITY_TURN_180_TIMEOUT_MS

    def start(self, pattern):
        if tuple(pattern) != START_PATTERN:
            return self.stop("A upper needs the ramp-facing 1111 start; stopped")
        baseline = self.hall.calibrate()
        self.output("Hall baseline %.3f V (keep boxes away from the sensor at start)" % baseline)
        return self.start_from_ramp(pattern)


ENTRY_CONTROLLER = UpperAHallTest


def run_route(pins, drive, clock, gripper, output=print, **options):
    return common.run_route(ENTRY_CONTROLLER, pins, drive, clock, gripper, output, **options)


def board_main():
    run_button_mission(ENTRY_CONTROLLER, "A upper Hall full test")


if __name__ == "__main__":
    board_main()
'''


def build_route(route, area=False):
    if route not in ROUTES:
        raise ValueError("Unknown standalone Competition route")
    if area and route != "b_lower":
        raise ValueError("Only the BL area entry is configured")
    core_source, core_names = section("Competition/first_competition.py", exclude=(
        "run_slow_line", "_competition_routes", "CompetitionMission", "run_competition", "board_main"))
    map_source, map_names = section("Competition/field_map.py")
    lower_source, lower_names = section("Competition/a_lower_test.py",
                                        exclude=("run_route", "board_main"), strip_relative_import=True)
    common_source, common_names = section("Competition/route_common.py",
                                          exclude=(("board_main",) if route == "a_upper" else ("run_route", "board_main")), strip_relative_import=True)
    profile_source, unused = section("Competition/" + route + "_test.py",
                                     exclude=("run_route", "board_main"), strip_relative_import=True)
    entry = ENTRY[ENTRY.index("ENTRY_CONTROLLER ="):]
    settings = '''
FULL_AL_ROUTE = True
TEST_REVISION = common.COMMON_REVISION + " | " + PROFILE["name"]
ROUTE_LABEL = "%s1%s..%s6%s -> %s -> home" % (
    PROFILE["rack"], PROFILE["level"], PROFILE["rack"], PROFILE["level"], PROFILE["destination"])
'''
    if route == "a_upper":
        polarity_source, unused = section("Competition/polarity_competition.py", include=(
            "POLARITY_REVISION", "HALL_GPIO", "HALL_THRESHOLD_V", "HALL_SAMPLES", "HALL_VREF",
            "POLARITY_SIDE", "HALL_THRESHOLD_UPPER_V", "UPPER_SPUR_END_CONFIRMATIONS", "UPPER_END_ON_ONE_FRONT", "UPPER_RIGHT_ONLY_END_MS", "UPPER_SPUR_MIN_MS", "DESCENT_PAIR_WINDOW_SAMPLES", "DESCENT_TURN_AT_FIRST_CROSSING", "BOX_EDGE_COUNTS_IN_PROGRESS", "EXIT_BOX_EDGE_BEFORE_CORNER", "OUTER_CORNER_IGNORE_MS", "CORNER_SIDE_QUIET_MS", "MAIN_STEER_KEEPS_DIFFERENCE", "_KeepDifferenceDrive", "DESCENT_STAGES", "UPPER_DESCENT_STEER", "UPPER_DESCENT_STEER_STAGES", "_PairCrossingGate", "HALL_APPROACH_MS", "HALL_SETTLE_MS", "POLARITY_GRIPPER_OPEN_DEG", "POLARITY_GRIPPER_CLOSED_DEG", "POLARITY_TILT_CARRY_DEG",
            "POLARITY_TURN_180_TIMEOUT_MS", "POLARITY_RAMP_DUTY", "UPPER_PICKUP_EXIT_EXTRA_MS",
            "RAMP_CLIMB_DUTY", "GREEN_LOST_RIGHT_BOOST", "RAMP_CLIMB_STAGES", "POLARITY_MAIN_DUTY", "MAIN_LINE_STAGES", "MAX_SPEED_MODE", "MAX_MODE_PIVOT_DUTY",
            "AU_EXIT_EXTRA_MS", "AU_EXIT_LINE", "UPPER_EXIT_SQUARE_UP", "UPPER_EXIT_SQUARE_UP_MS", "UPPER_EXIT_REVERSE_TIMEOUT_MS", "_LoadedUpperPivot", "_UpperExit", "A_LOWER_BAY_RIGHT_BIAS", "A_UPPER_BAY_LEFT_BIAS", "BAY_ENTRY_BIAS", "A_LOWER_BAY_LINK_EXTRA_MS", "_BiasDrive",
            "BUTTON_GPIO", "BUTTON_DEBOUNCE_MS", "ROUTE_TRACE_INTERVAL_MS", "ROUTE_TRACE_MAX_SAMPLES", "ROUTE_TRACE_MAX_EVENTS", "ROUTE_TRACE_KEEPALIVE_MS", "_merge_trace",
            "ROUTE_TRACE_FILE", "ROUTE_TRACE_PREVIOUS", "ROUTE_TRACE_HISTORY", "TRACE_FLUSH", "LIVE_TRACE_PRINT", "flush_trace", "ROUTE_TRACE_KEEP_MIN_BYTES", "HOME_LEG_RECOVERY_MS", "FINISH_MARKER_WINDOW_MS", "FINISH_LEG_MAX_MS", "_keep_previous_trace", "SIDE_LOADINGS", "HallSensor", "_HallApproach", "_ExtraTurn",
            "_RecordingDrive", "_side_geometry", "PolarityMixin", "polarity_route",
            "board_hall_sensor", "_Ring", "_merge_trace_lines", "_save_route_trace", "run_button_mission"))
        settings += "\n" + polarity_source
        entry = AU_HALL_ENTRY
    if area:
        settings = settings.replace("FULL_AL_ROUTE = True", "FULL_AL_ROUTE = False")
        settings = settings.replace('PROFILE["destination"])', '"polarity loading")')
        polarity_source, unused = section("Competition/polarity_competition.py", include=(
            "HALL_GPIO", "HALL_THRESHOLD_V", "HALL_SAMPLES", "HALL_VREF", "POLARITY_SIDE", "HALL_THRESHOLD_UPPER_V", "UPPER_SPUR_END_CONFIRMATIONS", "UPPER_END_ON_ONE_FRONT", "UPPER_RIGHT_ONLY_END_MS", "UPPER_SPUR_MIN_MS", "DESCENT_PAIR_WINDOW_SAMPLES", "DESCENT_TURN_AT_FIRST_CROSSING", "BOX_EDGE_COUNTS_IN_PROGRESS", "EXIT_BOX_EDGE_BEFORE_CORNER", "OUTER_CORNER_IGNORE_MS", "CORNER_SIDE_QUIET_MS", "HOME_LEG_RECOVERY_MS", "FINISH_MARKER_WINDOW_MS", "FINISH_LEG_MAX_MS", "MAIN_STEER_KEEPS_DIFFERENCE", "_KeepDifferenceDrive", "DESCENT_STAGES", "UPPER_DESCENT_STEER", "UPPER_DESCENT_STEER_STAGES", "_PairCrossingGate",
            "HALL_APPROACH_MS", "HALL_SETTLE_MS",
            "UPPER_PICKUP_EXIT_EXTRA_MS", "SIDE_LOADINGS", "RAMP_CLIMB_DUTY", "GREEN_LOST_RIGHT_BOOST", "RAMP_CLIMB_STAGES", "POLARITY_MAIN_DUTY", "MAIN_LINE_STAGES", "MAX_SPEED_MODE", "MAX_MODE_PIVOT_DUTY",
            "AU_EXIT_EXTRA_MS", "AU_EXIT_LINE", "UPPER_EXIT_SQUARE_UP", "UPPER_EXIT_SQUARE_UP_MS", "UPPER_EXIT_REVERSE_TIMEOUT_MS", "_LoadedUpperPivot", "_UpperExit", "A_LOWER_BAY_RIGHT_BIAS", "A_UPPER_BAY_LEFT_BIAS", "BAY_ENTRY_BIAS", "A_LOWER_BAY_LINK_EXTRA_MS", "_BiasDrive",
            "HallSensor", "_HallApproach", "_RecordingDrive", "_ExtraTurn",
            "_side_geometry", "PolarityMixin"))
        settings += ('\nTEST_REVISION += " | first-left-area-hall-approach"\n'
                     + polarity_source + "\n\n" + BL_AREA_ENTRY)
        entry = entry.replace("print(run_route(pins, drive, clock, gripper))",
                              "print(run_route(pins, drive, clock, gripper, hall=_board_hall_sensor()))")
    contents = ("\"\"\"Generated standalone Competition route. Run explicitly via the Pico REPL.\n"
                "Source: tools/build_competition_routes.py and current Competition modules.\n"
                "Edit the source modules, then rebuild; no on-board project imports are needed.\n\"\"\"\n\n"
                "class _BundleNamespace:\n    pass\n\n"
                + core_source + namespace("core", core_names) + "\n\n"
                + map_source + namespace("field_map", map_names) + "\n\n"
                + lower_source + namespace("lower", lower_names) + "\n\n"
                + "lower.core = core\nlower.field_map = field_map\n\n"
                + common_source + namespace("common", common_names) + "\n\n"
                + "common.lower = lower\n\n"
                + profile_source + "\n\n" + settings + "\n\n" + entry)
    ast.parse(contents)
    return contents


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    options = parser.parse_args()
    targets = [(route, False) for route in ROUTES] + [("b_lower", True)]
    for route, area in targets:
        path = ROOT / "Competition" / (route + ("_area_test.py" if area else "_full_test.py"))
        contents = build_route(route, area=area)
        if options.check:
            if not path.exists() or path.read_text(encoding="utf-8") != contents:
                raise SystemExit(path.name + " is out of date; rebuild it")
            print(path.name + " matches its sources")
        else:
            path.write_text(contents, encoding="utf-8", newline="\n")
            print("Built Competition/" + path.name)


if __name__ == "__main__":
    main()
