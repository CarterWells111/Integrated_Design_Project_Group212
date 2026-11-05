"""Safe phase-1 entry point and reusable cooperative run loop."""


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


def main():
    # Never instantiate GPIO/PWM or start a demonstration on import/boot.
    print("Phase 1: hardware execution is disabled; no real adapters are configured.")
    print("Desktop demo: python -m tools.simulate")
    print("Read docs/PHASE1.md before connecting real hardware.")


if __name__ == "__main__":
    main()
