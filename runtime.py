"""Cooperative runner shared by the competition and line-test entries."""


def run(mission, buttons, clock, poll_ms=10):
    """buttons.read() returns (start_requested, stop_requested)."""
    try:
        if (not isinstance(poll_ms, int) or isinstance(poll_ms, bool)
                or poll_ms <= 0):
            raise ValueError("poll_ms must be a positive integer")
        while not mission.is_terminal():
            start, stop = buttons.read()
            mission.tick(start=start, stop=stop)
            if not mission.is_terminal():
                clock.sleep_ms(poll_ms)
    finally:
        mission.stop()
    return mission.state
