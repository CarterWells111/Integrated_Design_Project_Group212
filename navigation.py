"""Dimension-free navigation from symbolic routes and observed events.

The motion adapter must implement real line following, branch recognition,
turn completion and station alignment. This module never touches hardware.
"""

from interfaces import ARRIVED, DONE, ERROR, RUNNING


class EventNavigation:
    DIRECTIONS = ("LEFT", "STRAIGHT", "RIGHT")

    def __init__(self, routes, motion, clock, initial_location,
                 event_confirmations=2, step_timeout_ms=10000,
                 turn_timeout_ms=3000, lost_line_timeout_ms=500):
        for value in (event_confirmations, step_timeout_ms, turn_timeout_ms,
                      lost_line_timeout_ms):
            if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
                raise ValueError("event confirmation and timeout limits must be positive integers")
        if not isinstance(initial_location, str) or not initial_location:
            raise ValueError("initial_location must be an identified start location")
        self.routes = dict(routes)
        self.motion = motion
        self.clock = clock
        self.location = initial_location
        self.event_confirmations = event_confirmations
        self.step_timeout_ms = step_timeout_ms
        self.turn_timeout_ms = turn_timeout_ms
        self.lost_line_timeout_ms = lost_line_timeout_ms
        self.status = ARRIVED
        self.error = None
        self._active = False
        self._target = None
        self._steps = ()
        self._index = 0

    def start(self, target):
        if self._active:
            raise RuntimeError("navigation is already active")
        if self.location is None:
            raise RuntimeError("location unknown; re-establish a known start before a new mission")
        if target == self.location:
            self.motion.stop()
            self.status = ARRIVED
            return
        steps = self.routes.get((self.location, target))
        if not steps:
            raise ValueError("no symbolic route from %s to %s" % (self.location, target))
        for step in steps:
            if not isinstance(step, (tuple, list)) or len(step) != 2:
                raise ValueError("route steps must be (event, action/marker) pairs")
            kind, value = step
            if kind == "JUNCTION" and value in self.DIRECTIONS:
                continue
            if kind == "MANEUVER" and value == "UTURN":
                continue
            if kind == "MARKER" and isinstance(value, str) and value:
                continue
            raise ValueError("invalid symbolic route step")
        if steps[-1][0] != "MARKER":
            raise ValueError("a route must finish at an observable arrival/alignment event")
        self._steps = tuple(steps)
        self._target = target
        self._index = 0
        self._step_since = self.clock.now_ms()
        self._turn_since = None
        self._lost_since = None
        self._turning = False
        self._junction_armed = False
        self._clear_count = 0
        self._junction_key = None
        self._junction_count = 0
        self._marker_clear_counts = {value: 0 for kind, value in steps if kind == "MARKER"}
        self._marker_ready = set()
        self._marker_count = 0
        self.error = None
        self.status = RUNNING
        self._active = True

    def update(self):
        if not self._active:
            return self.status
        try:
            now = self.clock.now_ms()
            if (not self._turning
                    and self.clock.diff_ms(now, self._step_since) >= self.step_timeout_ms):
                return self._fail("step timeout; no expected sensor event")
            frame = self.motion.observe()
            if not isinstance(frame, dict) or type(frame.get("line_visible")) is not bool:
                return self._fail("invalid motion observation")
            if frame.get("blocked", False):
                return self._fail("path blocked")
            branches = frame.get("branches")
            if branches is not None:
                if (not isinstance(branches, (tuple, list)) or not branches
                        or any(value not in self.DIRECTIONS for value in branches)):
                    return self._fail("uncertain or invalid junction branches")
            marker = frame.get("marker")
            if marker is not None and (not isinstance(marker, str) or not marker):
                return self._fail("invalid station marker observation")
            # Remember reliable departure evidence for upcoming markers, even
            # while turning. Arrival may already be visible when a turn ends.
            reliable = frame["line_visible"] or branches is not None or marker is not None
            for label in self._marker_clear_counts:
                if reliable and marker != label:
                    self._marker_clear_counts[label] += 1
                    if self._marker_clear_counts[label] >= self.event_confirmations:
                        self._marker_ready.add(label)
                else:
                    self._marker_clear_counts[label] = 0
            if self._turning:
                return self._update_turn(now)
            if branches is None:
                self._junction_count = 0
                self._junction_key = None
                self._clear_count = self._clear_count + 1 if frame["line_visible"] else 0
                if self._clear_count >= self.event_confirmations:
                    self._junction_armed = True
            else:
                self._clear_count = 0
            kind, expected = self._steps[self._index]
            if kind == "MANEUVER":
                self._begin_turn(expected, now)
                return self.status
            if kind == "MARKER":
                if marker != expected:
                    self._marker_count = 0
                elif expected in self._marker_ready:
                    # Hold position while confirming a candidate arrival event.
                    self.motion.stop()
                    self._marker_count += 1
                    if self._marker_count >= self.event_confirmations:
                        self._advance(now)
                    return self.status
            if branches is not None and self._junction_armed:
                key = tuple(sorted(branches))
                self._junction_count = self._junction_count + 1 if key == self._junction_key else 1
                self._junction_key = key
                self.motion.stop()
                if self._junction_count >= self.event_confirmations:
                    if kind != "JUNCTION":
                        return self._fail("unexpected junction; route context is not established")
                    if expected not in branches:
                        return self._fail("required branch is unavailable: " + expected)
                    self._begin_turn(expected, now)
                return self.status
            if frame["line_visible"] or branches is not None:
                self._lost_since = None
                self.motion.follow_line()
            else:
                self.motion.stop()
                if self._lost_since is None:
                    self._lost_since = now
                elif self.clock.diff_ms(now, self._lost_since) >= self.lost_line_timeout_ms:
                    return self._fail("line lost beyond recovery window")
        except Exception as exc:
            return self._fail("motion adapter failure: " + str(exc))
        return self.status

    def _begin_turn(self, direction, now):
        self.motion.begin_turn(direction)
        self._turning = True
        self._turn_since = now
        self._junction_armed = False
        self._clear_count = 0
        self._junction_count = 0
        self._lost_since = None

    def _update_turn(self, now):
        if self.clock.diff_ms(now, self._turn_since) >= self.turn_timeout_ms:
            return self._fail("turn timeout; no turn-completion feedback")
        status = self.motion.update_turn()
        if status == DONE:
            self.motion.stop()
            self._turning = False
            self._clear_count = 0
            self._advance(now)
        elif status != RUNNING:
            return self._fail("turn adapter reported " + str(status))
        return self.status

    def _advance(self, now):
        kind, value = self._steps[self._index]
        if kind == "MARKER":
            self._marker_ready.discard(value)
            self._marker_clear_counts[value] = 0
        self._index += 1
        self._step_since = now
        self._lost_since = None
        self._marker_count = 0
        self._junction_armed = False
        self._clear_count = 0
        self._junction_count = 0
        self._junction_key = None
        if self._index == len(self._steps):
            self.motion.stop()
            self.location = self._target
            self._active = False
            self.status = ARRIVED

    def _fail(self, reason):
        self.error = reason
        self.location = None
        self._active = False
        self.status = ERROR
        try:
            self.motion.stop()
        except Exception as exc:
            self.error += "; stopping failed: " + str(exc)
        return ERROR

    def stop(self):
        if self._active:
            self.location = None
        self._active = False
        self.status = ERROR
        self.motion.stop()
