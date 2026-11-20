"""Portable configuration types. No GPIO pins or live route are selected."""

from interfaces import NORTH, SOUTH

# Confirmed on the bench (REPL, 11 Nov 2026) and by PicoBot - Getting Started.
CONTROLLER_FAMILY = "PicoBot based on Raspberry Pi Pico 2 (RP2350)"
FIRMWARE_VERSION = "MicroPython v1.29.0 (RPI_PICO2 build)"
PIN_MAP = {}  # Agree with electronics; upstream examples are not our wiring.
AMBER_LIGHT_POLICY = None  # Resolve the task's conflicting start-area wording.

# Task-document limits, NOT measurements of a built vehicle or the field.
COURSE_LIMITS = {
    "body_length_mm": 200,
    "body_width_mm": 180,
    "mass_g": 1000,
    "preferred_mass_g": 800,
    "package_nominal_side_mm": 50,
    "package_side_variation_mm": 10,
    "transport_lift_max_mm": 30,
}


class Limits:
    """Provisional guard limits; these are not measured hardware timings."""

    def __init__(self, navigation_timeout_ms=15000, cargo_timeout_ms=5000,
                 inspect_attempts=3, inspect_interval_ms=100,
                 run_timeout_ms=300000):
        values = (navigation_timeout_ms, cargo_timeout_ms, inspect_attempts,
                  inspect_interval_ms, run_timeout_ms)
        for value in values:
            if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
                raise ValueError("timeouts and inspection limits must be positive integers")
        self.navigation_timeout_ms = navigation_timeout_ms
        self.cargo_timeout_ms = cargo_timeout_ms
        self.inspect_attempts = inspect_attempts
        self.inspect_interval_ms = inspect_interval_ms
        self.run_timeout_ms = run_timeout_ms


class MissionPlan:
    """Map (pickup, polarity) to a depot, preserving level/location context."""

    def __init__(self, pickups, destinations, home, max_deliveries=2):
        self.pickups = tuple(pickups)
        self.destinations = dict(destinations)
        self.home = home
        if not isinstance(home, str) or not home:
            raise ValueError("home must be a non-empty target identifier")
        if (not isinstance(max_deliveries, int) or isinstance(max_deliveries, bool)
                or max_deliveries <= 0):
            raise ValueError("max_deliveries must be a positive integer")
        self.max_deliveries = max_deliveries
        for pickup in self.pickups:
            if not isinstance(pickup, str) or not pickup:
                raise ValueError("pickups must have non-empty target identifiers")
            for polarity in (NORTH, SOUTH):
                destination = self.destinations.get((pickup, polarity))
                if not isinstance(destination, str) or not destination:
                    raise ValueError("each pickup needs north and south destination mappings")

    def depot_for(self, pickup, polarity):
        return self.destinations[(pickup, polarity)]
