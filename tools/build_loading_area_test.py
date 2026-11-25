"""Generate import-safe, self-contained AL full-route and rack-area serial tests."""

import argparse
import ast
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
DESTINATION = ROOT / "Competition" / "loading_area_test.py"
FULL_DESTINATION = ROOT / "Competition" / "a_lower_full_test.py"


ENTRY = r'''
# Generated entries share the same AL controller and validated rack-link actions.
FULL_AL_ROUTE = False
ENTRY_CONFIRMATIONS = MARKER_CONFIRMATIONS
ENTRY_TIMEOUT_MS = LEG_TIMEOUT_MS
TEST_REVISION = REVISION if FULL_AL_ROUTE else "loading-area-single-v10-spur-end-guard"
ROUTE_LABEL = "A1L..A6L -> Loading 1 -> home"
AREA_ORIGIN = "first RIGHT entry"
AREA_START_MESSAGE = "Place before A1L, facing north, with only the fronts HIGH (1100)."
# Rack-link tuning and reverse steering are shared with the full AL controller.


class LoadingAreaController(CompetitionController):
    """First stable RIGHT signal enters A1L; then use the full existing AL route."""

    def __init__(self, drive, clock, gripper, output=print,
                 test_pickup_bay=TEST_PICKUP_BAY, detector=None):
        self.entry_samples = 0
        CompetitionController.__init__(self, drive, clock, gripper,
                                        output, test_pickup_bay, detector)

    def start(self, pattern):
        self.drive.stop()
        if self.stage != "READY":
            raise ValueError("Create a new controller for another deliberate test")
        if tuple(pattern) != (1, 1, 0, 0):
            return self.stop("Start before A1L with only the two front sensors HIGH (1100); stopped")
        if self.gripper is None:
            return self.stop("A configured gripper port is required; stopped")
        self._stage("WAIT_RIGHT_ENTRY", self.clock.now_ms())
        self.output("Follow north: first stable RIGHT HIGH enters A1L; no box departure or branch-3 count")
        if self.detector is None:
            self.output("TEST pickup: %s; stopped close/wait, reverse/180, Loading 1 release, then home" %
                        ("none" if self.test_pickup_bay is None
                         else SLOTS[self.test_pickup_bay - 1]))
        return None

    def _step(self, pattern):
        if (self.stage != "WAIT_RIGHT_ENTRY" or self.terminal is not None
                or self.action is not None):
            return CompetitionController._step(self, pattern)
        if len(pattern) != 4 or any(type(value) is not int or value not in (0, 1) for value in pattern):
            return self.stop("Invalid line sensor reading; stopped")
        now = self.clock.now_ms()
        if self.clock.diff_ms(now, self.stage_started) >= ENTRY_TIMEOUT_MS:
            return self.stop("Right-side entry not detected before timeout; stopped")
        self.entry_samples = self.entry_samples + 1 if pattern[3] else 0
        if self.entry_samples >= ENTRY_CONFIRMATIONS:
            self.output("First RIGHT entry confirmed: pivoting RIGHT into A1L")
            self._begin(self._pivot("RIGHT", now, bay=True), "SPUR_IN")
            return None
        return self._follow(pattern, now)


ENTRY_CONTROLLER = CompetitionController if FULL_AL_ROUTE else LoadingAreaController
START_PATTERN = (1, 1, 1, 1) if FULL_AL_ROUTE else (1, 1, 0, 0)


def run_route(pins, drive, clock, gripper, output=print, **options):
    controller = ENTRY_CONTROLLER(drive, clock, gripper, output, **options)
    try:
        result = controller.start(tuple(pin.value() for pin in pins))
        output(TEST_REVISION + " | FL/FR/SL/SR | signed physical wheel commands")
        previous = None
        while result is None:
            pattern = read_drive_pattern(pins, drive)
            result = controller.step(pattern)
            feedback = (pattern, controller.stage,
                        controller.action.label if controller.action is not None else "FOLLOW",
                        getattr(drive, "wheel_duties", controller.reverse_drive.last))
            if feedback != previous:
                output("FL/FR/SL/SR=%s | %s | %s | Left=%+.3f Right=%+.3f" %
                       ("".join(map(str, pattern)), feedback[1], feedback[2],
                        feedback[3][0], feedback[3][1]))
                previous = feedback
            if result is None:
                clock.sleep_ms(POLL_MS)
        return result
    finally:
        controller.stop()


def board_main():
    """Console start; no automatic route launch and no repository imports."""
    _valid_gripper_angles(START_GRIPPER_OPEN_DEG, GRIPPER_CLOSED_DEG)
    from machine import Pin, PWM

    button = Pin(22, Pin.IN, Pin.PULL_UP)

    class ButtonStop(Exception):
        pass

    class StopClock(SystemClock):
        def sleep_ms(self, duration):
            if not button.value():
                raise ButtonStop()
            time.sleep_ms(duration)

    pins = tuple(Pin(gpio, Pin.IN) for gpio in SENSOR_GPIOS)
    left_dir, left_pwm, unused = DRIVE_MOTORS[0]
    drive = build_drive(Pin, PWM, motor_config=(
        (left_dir, left_pwm, POWERED_LEFT_FORWARD_SIGN), DRIVE_MOTORS[1]))
    try:
        gripper = ServoGripper(Pin, PWM, START_GRIPPER_OPEN_DEG, GRIPPER_CLOSED_DEG,
                               tilt_gpio=TILT_GPIO)
        while True:
            origin = "start box" if FULL_AL_ROUTE else AREA_ORIGIN
            command = input("Type start for %s -> %s (q to quit): " % (origin, ROUTE_LABEL)).strip().lower()
            if command == "q":
                return
            if command != "start":
                continue
            try:
                clock = StopClock()
                if not button.value():
                    raise ButtonStop()
                if tuple(pin.value() for pin in pins) != START_PATTERN:
                    print("Place in the start box facing the ramp, all sensors HIGH (1111)."
                          if FULL_AL_ROUTE else
                          AREA_START_MESSAGE)
                    continue
                open_gripper_before_route(gripper, drive, clock)
                print(run_route(pins, drive, clock, gripper))
            except ButtonStop:
                drive.stop()
                print("Stopped by button; deliberate new start required")
                while not button.value():
                    time.sleep_ms(POLL_MS)
    except KeyboardInterrupt:
        print("Stopped")
    finally:
        drive.stop()


if __name__ == "__main__":
    board_main()
'''


def section(relative_path, exclude=(), strip_relative_import=False, include=None):
    source = (ROOT / relative_path).read_text(encoding="utf-8")
    tree = ast.parse(source)
    blocks = []
    names = []
    for node in tree.body:
        node_names = []
        if isinstance(node, ast.Expr) and isinstance(node.value, ast.Constant) and isinstance(node.value.value, str):
            continue
        if isinstance(node, ast.If):  # Never bundle an existing executable entry.
            continue
        if strip_relative_import and isinstance(node, ast.Try):
            continue
        if isinstance(node, (ast.FunctionDef, ast.ClassDef)):
            if node.name in exclude:
                continue
            node_names.append(node.name)
        elif isinstance(node, (ast.Assign, ast.AnnAssign)):
            targets = node.targets if isinstance(node, ast.Assign) else [node.target]
            node_names.extend(target.id for target in targets if isinstance(target, ast.Name))
        elif isinstance(node, ast.Import):
            node_names.extend(alias.asname or alias.name.split(".")[0] for alias in node.names)
        if include is not None and not any(name in include for name in node_names):
            continue
        names.extend(node_names)
        blocks.append(ast.get_source_segment(source, node))
    return "\n\n".join(blocks), tuple(dict.fromkeys(names))


def namespace(name, names):
    return ("\n%s = _BundleNamespace()\n" % name
            + "for _bundle_name in %r:\n" % (names,)
            + "    if _bundle_name in globals():\n"
            + "        setattr(%s, _bundle_name, globals()[_bundle_name])\n" % name)


def build(full_route=False):
    core_source, core_names = section("Competition/first_competition.py", exclude=(
        "run_slow_line", "_competition_routes", "CompetitionMission", "run_competition", "board_main"))
    map_source, map_names = section("Competition/field_map.py")
    al_source, unused = section("Competition/a_lower_test.py", exclude=("run_route", "board_main"),
                                strip_relative_import=True)
    entry = ENTRY.replace("FULL_AL_ROUTE = False", "FULL_AL_ROUTE = True") if full_route else ENTRY
    return ("\"\"\"Generated standalone AL test. Run this file through the Pico REPL.\n"
            "Source: tools/build_loading_area_test.py and current Competition modules.\n"
            "Do not edit copied definitions here; rebuild after changes to their sources.\n\"\"\"\n\n"
            "class _BundleNamespace:\n    pass\n\n"
            + core_source + namespace("core", core_names) + "\n\n"
            + map_source + namespace("field_map", map_names) + "\n\n"
            + al_source + "\n\n" + entry.lstrip())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    options = parser.parse_args()
    for path, full_route in ((DESTINATION, False), (FULL_DESTINATION, True)):
        contents = build(full_route=full_route)
        ast.parse(contents)
        if options.check:
            if not path.exists() or path.read_text(encoding="utf-8") != contents:
                raise SystemExit(path.name + " is out of date; rebuild it")
            print(path.name + " matches its sources")
        else:
            path.write_text(contents, encoding="utf-8", newline="\n")
            print("Built Competition/" + path.name)


if __name__ == "__main__":
    main()
