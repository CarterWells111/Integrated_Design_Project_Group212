"""Dedicated MicroPython entry staged as main.py for the line test."""

from line_test_1116.route import FINISH, HOME_MARKER, ROUTES, START
from line_test_1116.runner import LineTestMission
from motion import LineMotion
from navigation import EventNavigation, validate_route_steps
from runtime import run
from timing import SystemClock


def run_line_test(motion, buttons, indicators, start_facing_east, clock, *,
                  poll_ms=10, navigation_settings=None, mission_settings=None):
    """Assemble the fixed route using verified, caller-created device ports."""
    motion.stop()
    if not isinstance(motion, LineMotion) or motion.home_marker != HOME_MARKER:
        raise ValueError("use LineMotion with the line test home marker")
    if not callable(start_facing_east):
        raise ValueError("provide the verified east-facing start check")
    routes = {pair: validate_route_steps(steps) for pair, steps in ROUTES.items()}
    navigation = EventNavigation(routes, motion, clock, START, parking_target=FINISH,
                                 **(navigation_settings or {}))

    def start_ready():
        if start_facing_east() is not True:
            return False
        frame = motion.observe()
        return (frame["marker"] == HOME_MARKER and frame["stationary"]
                and not frame["blocked"])

    mission = LineTestMission(navigation, indicators, clock, start_ready,
                              **(mission_settings or {}))
    run(mission, buttons, clock, poll_ms=poll_ms)
    return mission


def main():
    try:
        import line_test_hardware as hardware
    except ImportError as exc:
        print("Line test disabled. Configure the verified line_test_hardware module.", exc)
        return
    if getattr(hardware, "ENABLE_LINE_TEST", False) is not True:
        print("Line test disabled. Enable the verified board configuration first.")
        return
    clock = SystemClock()
    mission = run_line_test(clock=clock, **hardware.build_ports(clock))
    print("Line test result:", mission.state, mission.error, mission.cleanup_errors)


if __name__ == "__main__":
    main()
