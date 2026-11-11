"""Bounded four-sensor junction search and alignment for the line test."""

from interfaces import DONE, ERROR, RUNNING
from motion import LineMotion


CENTER = (1, 1, 0, 0)
REAR_ONLY = (0, 1, 0, 0)
ALL_HIGH = (1, 1, 1, 1)


class _JunctionSearch:
    def __init__(self, drive, clock, *, power, pulse_ms, timeout_ms, max_pulses, confirmations):
        if type(power) not in (int, float) or not 0 < power <= 1:
            raise ValueError("search power must be in (0, 1]")
        if any(type(value) is not int or value <= 0
               for value in (pulse_ms, timeout_ms, max_pulses, confirmations)):
            raise ValueError("search timings, pulse count and confirmations must be positive integers")
        if pulse_ms > timeout_ms:
            raise ValueError("a search pulse must fit within the search timeout")
        self.drive = drive
        self.clock = clock
        self.power = power
        self.pulse_ms = pulse_ms
        self.timeout_ms = timeout_ms
        self.max_pulses = max_pulses
        self.confirmations = confirmations

    def start(self, direction):
        self._started = self.clock.now_ms()
        self._direction = direction
        self._pulse_since = None
        self._pulses = 0
        self._matches = 0

    def hold(self):
        self.drive.stop()
        if self._pulse_since is not None:
            self._pulse_since = None
            self._direction = -self._direction

    def _can_continue(self, frame, now):
        front, rear, _, _ = frame["pattern"]
        return (not frame["blocked"] and (front or rear)
                and self.clock.diff_ms(now, self._started) < self.timeout_ms)

    def hold_candidate(self, frame):
        self.hold()
        self._matches = 0
        return RUNNING if self._can_continue(frame, self.clock.now_ms()) else ERROR

    def update(self, frame, matched, approach_power):
        now = self.clock.now_ms()
        if not self._can_continue(frame, now):
            self.hold()
            return ERROR
        if matched:
            self.hold()
            self._matches = self._matches + 1 if frame["stationary"] else 0
            return DONE if self._matches >= self.confirmations else RUNNING
        self._matches = 0

        if self._pulse_since is not None:
            # Start with a shorter excursion so the next pulse can scan across the starting point.
            duration = (self.pulse_ms + 1) // 2 if self._pulses == 1 else self.pulse_ms
            if self.clock.diff_ms(now, self._pulse_since) >= duration:
                self.hold()
                return RUNNING
        else:
            if not frame["stationary"]:
                self.hold()
                return RUNNING
            if self._pulses >= self.max_pulses:
                self.hold()
                return ERROR
            self._pulse_since = now
            self._pulses += 1
        command = self._direction * min(self.power, approach_power, frame["profile"].limit)
        self.drive.write(command, command)
        return RUNNING


class LineTestMotion(LineMotion):
    """Use the same measured side alignment for left and right branch turns."""

    def __init__(self, inputs, drive, calibration, track_patterns, junction_patterns, profiles,
                 *, clock, search_settings, **motion_settings):
        super().__init__(inputs, drive, calibration, track_patterns, junction_patterns, profiles,
                         **motion_settings)
        self._search = _JunctionSearch(drive, clock, **search_settings)
        self._starting = False
        self._probing = False
        self._aligning = None
        self.turn_error = None

    def begin_departure(self):
        """Allow the all-high patch from the verified start pose."""
        self._starting = True

    def observe(self):
        frame = super().observe()
        pattern = frame["pattern"]
        self._starting = self._starting and pattern == ALL_HIGH
        if self._starting:
            frame["branches"] = None
            frame["line_visible"] = True
            frame["line_error"] = 0
            frame["near_station"] = True
        frame["junction_clear"] = (frame["line_visible"] and pattern == CENTER
                                   and not frame["stationary"])
        frame["junction_probe"] = self._probing or (pattern == REAR_ONLY and frame["branches"] is None)
        return frame

    def hold_junction(self):
        """Pause while a candidate signature is confirmed, preserving the probe budget."""
        if self._probing:
            return self._search.hold_candidate(self._take_frame())
        self.stop()
        return RUNNING

    def search_for_junction(self):
        frame = self._take_frame()
        if not self._probing:
            self._search.start(1)
            self._probing = True
        recovered = frame["line_visible"] and frame["pattern"] == CENTER
        status = self._search.update(frame, recovered, self.approach_power)
        if status != RUNNING:
            self._probing = False
        return status

    def begin_junction_turn(self, direction, branches):
        if direction == "STRAIGHT":
            self.begin_turn(direction)
            return
        self.stop()
        self._aligning = (direction, tuple(sorted(branches)))
        self._search.start(-1)

    def update_turn(self):
        if self._aligning is None:
            return super().update_turn()

        frame = self._take_frame()
        direction, required = self._aligning
        observed = tuple(sorted(frame["branches"] or ()))
        side = 2 if direction == "LEFT" else 3
        if observed and direction not in observed:
            self.stop()
            self.turn_error = "junction alignment found an unrelated branch"
            return ERROR
        matched = observed == required and frame["pattern"][side] == 1
        status = self._search.update(frame, matched, self.approach_power)
        if status == DONE:
            self.begin_turn(direction)
            # Start the pivot on the same fresh sample that confirmed the stopped pose.
            self._frame = frame
            return super().update_turn()
        if status == ERROR:
            self.stop()
            self.turn_error = "junction alignment did not confirm the target branch within the search limits"
            return ERROR
        return RUNNING

    def stop(self):
        self._starting = False
        self._probing = False
        self._aligning = None
        self.turn_error = None
        super().stop()
