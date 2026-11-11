"""Dimension-free navigation from symbolic routes and observed events.

The motion adapter must implement real line following, branch recognition,
turn completion and station alignment. This module never touches hardware.
"""

from interfaces import ARRIVED, DONE, ERROR, RUNNING


DIRECTIONS = ("LEFT", "STRAIGHT", "RIGHT")


def validate_route_steps(steps):
    """Validate one route and copy its steps into immutable pairs."""
    if not isinstance(steps, (tuple, list)) or not steps:
        raise ValueError("a route needs a non-empty sequence of steps")
    normalized = []
    for step in steps:
        if not isinstance(step, (tuple, list)) or len(step) != 2:
            raise ValueError("route steps must be (event, action/marker) pairs")
        kind, value = step
        if kind in ("CHECKED_JUNCTION", "OPTIONAL_JUNCTION"):
            if not isinstance(value, (tuple, list)) or len(value) != 2:
                raise ValueError("checked junction requires (direction, branches)")
            direction, branches = value
            if (not isinstance(branches, (tuple, list)) or direction not in branches
                    or any(branch not in DIRECTIONS for branch in branches)
                    or len(set(branches)) != len(branches)):
                raise ValueError("invalid checked junction branches")
            value = (direction, tuple(sorted(branches)))
            if kind == "OPTIONAL_JUNCTION" and (normalized or direction != "STRAIGHT"):
                raise ValueError("optional junction must be a straight departure at step zero")
        elif not ((kind == "JUNCTION" and value in DIRECTIONS)
                  or (kind == "MANEUVER" and value == "UTURN")
                  or (kind == "MARKER" and isinstance(value, str) and value)):
            raise ValueError("invalid symbolic route step")
        normalized.append((kind, value))
    if normalized[0][0] == "OPTIONAL_JUNCTION":
        if (len(normalized) < 3 or normalized[1][0] != "CHECKED_JUNCTION"
                or normalized[0][1][1] == normalized[1][1][1]):
            raise ValueError("optional departure needs a distinct checked junction next")
    if steps[-1][0] != "MARKER":
        raise ValueError("a route must finish at an observable arrival/alignment event")
    return tuple(normalized)


class EventNavigation:
    DIRECTIONS = DIRECTIONS

    def __init__(self, routes, motion, clock, initial_location,
                 event_confirmations=2, step_timeout_ms=10000,
                 turn_timeout_ms=3000, lost_line_timeout_ms=500, *, parking_target=None):
        for value in (event_confirmations, step_timeout_ms, turn_timeout_ms,
                      lost_line_timeout_ms):
            if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
                raise ValueError("event confirmation and timeout limits must be positive integers")
        if not isinstance(initial_location, str) or not initial_location:
            raise ValueError("initial_location must be an identified start location")
        self.routes = dict(routes)
        if parking_target is None:
            parking_target = initial_location
        if not isinstance(parking_target, str) or not parking_target:
            raise ValueError("parking_target must be an identified home location")
        self.motion = motion
        self._parking_target = parking_target
        if getattr(motion, "home_marker", None) is not None:
            for pair, steps in self.routes.items():
                if isinstance(pair, tuple) and len(pair) == 2 and pair[1] == parking_target:
                    self._validated_steps(parking_target, steps)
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

    def _validated_steps(self, target, steps):
        steps = validate_route_steps(steps)
        parking_marker = getattr(self.motion, "home_marker", None)
        if (target == self._parking_target and parking_marker is not None
                and steps[-1] != ("MARKER", parking_marker)):
            raise ValueError("route into %s must finish at parking marker %s" % (target, parking_marker))
        return steps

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
        self._steps = self._validated_steps(target, steps)
        self._target = target
        self._index = 0
        self._step_since = self.clock.now_ms()
        self._turn_since = None
        self._lost_since = None
        self._turning = False
        self._junction_armed = self._steps[0][0] == "OPTIONAL_JUNCTION"
        self._clear_count = 0
        self._junction_key = None
        self._junction_count = 0
        self._marker_clear_counts = {value: 0 for kind, value in steps if kind == "MARKER"}
        self._marker_ready = set()
        self._marker_count = 0
        self._marker_holding = False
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
            blocked = frame.get("blocked", False)
            stationary = frame.get("stationary", True)
            if type(blocked) is not bool or type(stationary) is not bool:
                return self._fail("invalid obstacle or stationary feedback")
            if blocked:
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
                cleared = frame.get("junction_clear", frame["line_visible"])
                self._clear_count = self._clear_count + 1 if cleared else 0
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
                    self._marker_holding = False
                elif expected in self._marker_ready:
                    # Hold position while confirming a candidate arrival event.
                    self.motion.stop()
                    if stationary and (self._marker_holding or "stationary" not in frame):
                        self._marker_count += 1
                    else:
                        self._marker_count = 0
                    self._marker_holding = True
                    if self._marker_count >= self.event_confirmations:
                        self._advance(now)
                    return self.status
                if (expected in self._marker_ready
                        and self._target == self._parking_target
                        and self._index == len(self._steps) - 1
                        and expected == getattr(self.motion, "home_marker", None)
                        and frame.get("parking_approach") == expected
                        and branches is not None and "STRAIGHT" in branches):
                    # The center junction lies inside the box. A verified approach
                    # can continue straight while the whole body is still entering.
                    self._lost_since = None
                    self.motion.follow_line()
                    return self.status
            if branches is not None and self._junction_armed:
                key = tuple(sorted(branches))
                self._junction_count = self._junction_count + 1 if key == self._junction_key else 1
                self._junction_key = key
                hold = getattr(self.motion, "hold_junction", self.motion.stop)
                if hold() == ERROR:
                    return self._fail("junction search lost its line reference or exceeded its limits")
                if self._junction_count >= self.event_confirmations:
                    if kind == "OPTIONAL_JUNCTION" and key != expected[1]:
                        self._advance(now)
                        kind, expected = self._steps[self._index]
                    if kind in ("CHECKED_JUNCTION", "OPTIONAL_JUNCTION"):
                        expected, required_branches = expected
                        if key != required_branches:
                            return self._fail("junction branches do not match the route")
                    elif kind != "JUNCTION":
                        return self._fail("unexpected junction; route context is not established")
                    if expected not in branches:
                        return self._fail("required branch is unavailable: " + expected)
                    self._begin_turn(expected, now, key)
                return self.status
            if (self._junction_armed and kind in ("JUNCTION", "CHECKED_JUNCTION", "OPTIONAL_JUNCTION")
                    and frame.get("junction_probe")):
                if self.motion.search_for_junction() == ERROR:
                    return self._fail("junction search ended without a usable line reference or branch")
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

    def _begin_turn(self, direction, now, branches=None):
        prepare = getattr(self.motion, "begin_junction_turn", None)
        if branches is not None and prepare is not None:
            prepare(direction, branches)
        else:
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
            reason = getattr(self.motion, "turn_error", None)
            return self._fail(reason or "turn adapter reported " + str(status))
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
        self._marker_holding = False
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
