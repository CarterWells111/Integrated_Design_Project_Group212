"""Shared A/B contracts. Importing this module never configures hardware."""

RUNNING = "RUNNING"
ARRIVED = "ARRIVED"
DONE = "DONE"
ERROR = "ERROR"
EMPTY = "EMPTY"
NORTH = "N"
SOUTH = "S"
UNKNOWN = "UNKNOWN"
PICK = "PICK"
DROP = "DROP"


class Navigation:
    """B's non-blocking navigation interface; arrival includes stopping."""

    def start(self, target):
        raise NotImplementedError("navigation adapter is not configured")

    def update(self):
        raise NotImplementedError("navigation adapter is not configured")

    def stop(self):
        raise NotImplementedError("navigation adapter is not configured")


class Motion:
    """B's hardware-facing sensor and closed-loop motion port."""

    def observe(self):
        raise NotImplementedError("motion observation adapter is not configured")

    def follow_line(self):
        raise NotImplementedError("line-following adapter is not configured")

    def begin_turn(self, direction):
        raise NotImplementedError("turn adapter is not configured")

    def update_turn(self):
        raise NotImplementedError("turn adapter is not configured")

    def stop(self):
        raise NotImplementedError("motion adapter is not configured")


class Cargo:
    """A's sensing/actuator interface; all methods must return promptly."""

    def begin_inspection(self):
        """Discard observations from previous pickup locations."""
        raise NotImplementedError("cargo adapter is not configured")

    def inspect(self):
        raise NotImplementedError("cargo adapter is not configured")

    def check_holding(self):
        """Read fresh payload evidence while carrying. Return True, False or None."""
        raise NotImplementedError("holding feedback is not configured")

    def start(self, action):
        """Start an action. DROP requires fresh held-payload evidence before movement."""
        raise NotImplementedError("cargo adapter is not configured")

    def update(self):
        raise NotImplementedError("cargo adapter is not configured")

    def stop(self):
        raise NotImplementedError("cargo adapter is not configured")


class Indicators:
    def set_state(self, state, polarity):
        raise NotImplementedError("indicator adapter is not configured")

    def update(self):
        raise NotImplementedError("indicator adapter is not configured")

    def stop(self):
        raise NotImplementedError("indicator adapter is not configured")
