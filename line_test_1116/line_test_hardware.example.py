"""Local configuration template. Create line_test_hardware.py only after bench verification."""

ENABLE_LINE_TEST = False


def build_ports(clock):
    """Return keyword arguments for run_line_test() using zeroed hardware.

    motion: LineMotion with home_marker=HOME_MARKER and measured inputs.
    buttons: debounced read() returning start and stop requests. A fresh
             start press is required after power-on.
    indicators: StateIndicators with isolated outputs and agreed amber policy.
    start_facing_east: callable confirming the verified starting orientation.
    Optional: poll_ms, navigation_settings, mission_settings.
    """
    raise NotImplementedError("connect the bench-verified board ports before enabling")
