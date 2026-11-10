"""Synthetic adapters. No GPIO, transport, sensing or motor control occurs."""

from interfaces import ARRIVED, DONE, DROP, ERROR, PICK, RUNNING, UNKNOWN


class SimulatedNavigation:
    def __init__(self, travel_ticks=2):
        self.travel_ticks = travel_ticks
        self.targets = []
        self.stop_calls = 0
        self._remaining = None
        self._status = ERROR

    def start(self, target):
        if self._remaining is not None:
            raise RuntimeError("navigation is already active")
        self.targets.append(target)
        self._remaining = self.travel_ticks
        self._status = RUNNING

    def update(self):
        if self._remaining is None:
            return self._status
        self._remaining -= 1
        if self._remaining <= 0:
            self._remaining = None
            self._status = ARRIVED
        return self._status

    def stop(self):
        self.stop_calls += 1
        self._remaining = None
        self._status = ERROR


class SimulatedCargo:
    def __init__(self, readings, action_ticks=2):
        self.readings = list(readings)
        self.action_ticks = action_ticks
        self.actions = []
        self.inspect_calls = 0
        self.stop_calls = 0
        self._remaining = None
        self._status = ERROR

    def begin_inspection(self):
        # Supplied classifications are already discrete synthetic events.
        pass

    def inspect(self):
        self.inspect_calls += 1
        if self.readings:
            return self.readings.pop(0)
        return UNKNOWN

    def check_holding(self):
        return self._status == DONE and bool(self.actions) and self.actions[-1] == PICK

    def start(self, action):
        if action not in (PICK, DROP):
            raise ValueError("unknown cargo action")
        if self._remaining is not None:
            raise RuntimeError("cargo action is already active")
        if action == DROP and self.check_holding() is not True:
            raise RuntimeError("DROP requires a verified held package")
        self.actions.append(action)
        self._remaining = self.action_ticks
        self._status = RUNNING

    def update(self):
        if self._remaining is None:
            return self._status
        self._remaining -= 1
        if self._remaining <= 0:
            self._remaining = None
            self._status = DONE
        return self._status

    def stop(self):
        self.stop_calls += 1
        self._remaining = None
        self._status = ERROR


class SimulatedIndicators:
    def __init__(self):
        self.history = []
        self.stop_calls = 0
        self.update_calls = 0

    def set_state(self, state, polarity):
        self.history.append((state, polarity))

    def update(self):
        self.update_calls += 1

    def stop(self):
        self.stop_calls += 1


class SimulatedMotion:
    """A supplied sequence of observations; not a sensor or steering model."""

    def __init__(self, frames, turn_ticks=1):
        self.frames = list(frames)
        self.last = {"line_visible": True, "branches": None,
                     "marker": None, "blocked": False}
        self.turn_ticks = turn_ticks
        self.turns = []
        self.follows = 0
        self.stops = 0
        self.turn_remaining = 0

    def observe(self):
        if self.frames:
            self.last = self.frames.pop(0)
        return self.last

    def follow_line(self):
        self.follows += 1

    def begin_turn(self, direction):
        self.turns.append(direction)
        self.turn_remaining = self.turn_ticks

    def update_turn(self):
        self.turn_remaining -= 1
        return DONE if self.turn_remaining <= 0 else RUNNING

    def stop(self):
        self.stops += 1
