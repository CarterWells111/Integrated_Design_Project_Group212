"""Bundle the three additional Competition routes for direct Pico serial execution."""

import argparse
import ast

from tools.build_loading_area_test import ENTRY, ROOT, namespace, section


ROUTES = ("a_upper", "b_lower", "b_upper")


BL_AREA_ENTRY = '''
AREA_ORIGIN = "first LEFT entry"
AREA_START_MESSAGE = "Place before B1L, facing north, with only the fronts HIGH (1100)."


class LoadingAreaController(CompetitionController):
    """Enter B1L on the first stable LEFT signal, then reuse the complete BL route."""

    def __init__(self, drive, clock, gripper, output=print,
                 test_pickup_bay=TEST_PICKUP_BAY, detector=None):
        self.entry_samples = 0
        CompetitionController.__init__(self, drive, clock, gripper, output,
                                       test_pickup_bay, detector)

    def start(self, pattern):
        self.drive.stop()
        if self.stage != "READY":
            raise ValueError("Create a new controller for another deliberate test")
        if tuple(pattern) != (1, 1, 0, 0):
            return self.stop("Start before B1L with only the two front sensors HIGH (1100); stopped")
        if self.gripper is None:
            return self.stop("A configured gripper port is required; stopped")
        self._stage("WAIT_LEFT_ENTRY", self.clock.now_ms())
        self.output("Follow north: first stable LEFT HIGH enters B1L; no box departure or branch-3 count")
        self.output("TEST pickup: %s; close/wait, reverse/%d-contact turn, Loading 3 release, then home" %
                    ("detector" if self.detector is not None else
                     "none" if self.test_pickup_bay is None else self.slots[self.test_pickup_bay - 1],
                     self.pickup_turn_contacts))
        return None

    def _step(self, pattern):
        if (self.stage != "WAIT_LEFT_ENTRY" or self.terminal is not None
                or self.action is not None):
            return CompetitionController._step(self, pattern)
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
                                          exclude=("run_route", "board_main"), strip_relative_import=True)
    profile_source, unused = section("Competition/" + route + "_test.py",
                                     exclude=("run_route", "board_main"), strip_relative_import=True)
    entry = ENTRY[ENTRY.index("ENTRY_CONTROLLER ="):]
    settings = '''
FULL_AL_ROUTE = True
TEST_REVISION = common.COMMON_REVISION + " | " + PROFILE["name"]
ROUTE_LABEL = "%s1%s..%s6%s -> %s -> home" % (
    PROFILE["rack"], PROFILE["level"], PROFILE["rack"], PROFILE["level"], PROFILE["destination"])
'''
    if area:
        settings = settings.replace("FULL_AL_ROUTE = True", "FULL_AL_ROUTE = False")
        settings += '\nTEST_REVISION += " | first-left-area-entry"\n' + BL_AREA_ENTRY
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
