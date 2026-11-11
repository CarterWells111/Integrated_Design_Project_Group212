"""Calibrated line and motion control over injected sensor and motor ports."""

from interfaces import DONE, ERROR, RUNNING


def _finite(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and -float("inf") < value < float("inf"))


class LineCalibration:
    """Normalize each sensor with its measured background and line readings."""

    def __init__(self, positions, background, line, threshold):
        self.positions = tuple(positions)
        self.background = tuple(background)
        line = tuple(line)
        size = len(self.positions)
        if (size < 2 or len(self.background) != size or len(line) != size
                or not all(_finite(v) for v in self.positions + self.background + line)):
            raise ValueError("provide matching finite calibration for at least two sensors")
        if (not -1 <= self.positions[0] < 0 < self.positions[-1] <= 1
                or any(a >= b for a, b in zip(self.positions, self.positions[1:]))):
            raise ValueError("sensor positions must increase left to right across zero in [-1, 1]")
        self._span = tuple(value - floor for value, floor in zip(line, self.background))
        if any(not span or not _finite(span) for span in self._span):
            raise ValueError("each sensor needs distinct finite line and background readings")
        if not _finite(threshold) or not 0 < threshold <= 1:
            raise ValueError("line threshold must be in (0, 1]")
        self.threshold = threshold

    def read(self, raw):
        """Return an ordered binary pattern and the weighted line position."""
        if (not isinstance(raw, (tuple, list)) or len(raw) != len(self.positions)
                or not all(_finite(value) for value in raw)):
            raise ValueError("invalid raw line sensor readings")
        pattern = []
        weight = 0
        weighted_position = 0
        for index, value in enumerate(raw):
            strength = (value - self.background[index]) / self._span[index]
            active = strength >= self.threshold
            pattern.append(int(active))
            if active:
                strength = min(strength, 1)
                weight += strength
                weighted_position += strength * self.positions[index]
        return tuple(pattern), weighted_position / weight if weight else None


class FourSensorCalibration:
    """Calibrate downward-facing front, rear, left and right sensors in that order."""

    channel_count = 4

    def __init__(self, background, line, thresholds):
        for values in (background, line, thresholds):
            if (not isinstance(values, (tuple, list)) or len(values) != self.channel_count
                    or not all(_finite(value) for value in values)):
                raise ValueError("provide four finite values for each calibration setting")
        self._background = tuple(background)
        self._span = tuple(white - floor for white, floor in zip(line, background))
        if any(not span or not _finite(span) for span in self._span):
            raise ValueError("each sensor needs distinct finite line and background readings")
        if any(not 0 < threshold <= 1 for threshold in thresholds):
            raise ValueError("line thresholds must be in (0, 1]")
        self._thresholds = tuple(thresholds)

    def read(self, raw):
        """Return the line pattern and signed steering error from the side sensors."""
        if (not isinstance(raw, (tuple, list)) or len(raw) != self.channel_count
                or not all(_finite(value) for value in raw)):
            raise ValueError("expected four finite front, rear, left and right readings")
        strengths = tuple(max(0, min(1, (value - floor) / span))
                          for value, floor, span in zip(raw, self._background, self._span))
        pattern = tuple(int(strength >= threshold)
                        for strength, threshold in zip(strengths, self._thresholds))
        return pattern, strengths[3] - strengths[2] if any(pattern) else None

    def center_pattern(self, pattern):
        """Require the longitudinal sensors to agree for turn reacquisition."""
        return pattern[0] == pattern[1] == 1


class SpeedProfile:
    """Bounded normalized wheel commands for one load/terrain combination."""

    def __init__(self, follow, turn, limit):
        if (not all(_finite(v) for v in (follow, turn, limit))
                or not 0 < follow <= limit <= 1 or not 0 < turn <= limit):
            raise ValueError("follow and turn must be positive and at most the wheel limit")
        self.follow = follow
        self.turn = turn
        self.limit = limit


def _line_pattern(pattern, size):
    pattern = tuple(pattern)
    if (len(pattern) != size or not any(pattern)
            or any(type(value) is not int or value not in (0, 1) for value in pattern)):
        raise ValueError("line pattern must contain one 0/1 integer per sensor and an active bit")
    return pattern


class LineMotion:
    """Implement Motion with calibrated patterns, steering and turn feedback.

    Each update consumes at most one fresh inputs.sample() frame. The inputs
    provide line, stationary, blocked, loaded and ramp, and may provide station,
    aligned, parked and turn_exit. drive.write(left, right) takes signed commands.
    EventNavigation owns the lost-line, step and turn deadlines.
    """

    def __init__(self, inputs, drive, calibration, track_patterns, junction_patterns,
                 profiles, *, steer_gain, center_tolerance, approach_power,
                 turn_confirmations, home_marker, uturn_direction):
        size = getattr(calibration, "channel_count", None)
        if size is None:
            size = len(calibration.positions)
        self._tracks = set(_line_pattern(pattern, size) for pattern in track_patterns)
        if not self._tracks:
            raise ValueError("configure at least one ordinary line pattern")
        self._junctions = {}
        for pattern, branches in junction_patterns.items():
            pattern = _line_pattern(pattern, size)
            if (pattern in self._tracks or not isinstance(branches, (tuple, list))
                    or not branches or any(b not in ("LEFT", "STRAIGHT", "RIGHT") for b in branches)
                    or len(set(branches)) != len(branches)):
                raise ValueError("junction patterns need distinct, known branches and no track overlap")
            self._junctions[pattern] = tuple(branches)
        required = {(False, False), (True, False), (False, True), (True, True)}
        if (set(profiles) != required
                or not all(isinstance(profile, SpeedProfile) for profile in profiles.values())):
            raise ValueError("configure four speed profiles keyed by (loaded, ramp)")
        if (not _finite(steer_gain) or steer_gain <= 0
                or not _finite(center_tolerance) or not 0 <= center_tolerance < 1
                or not _finite(approach_power) or not 0 < approach_power <= 1):
            raise ValueError("invalid steering gain, center tolerance or approach power")
        if (type(turn_confirmations) is not int or turn_confirmations <= 0
                or not isinstance(home_marker, str) or not home_marker
                or uturn_direction not in ("LEFT", "RIGHT")):
            raise ValueError("configure turn confirmations, a home marker and a U-turn direction")
        self.inputs = inputs
        self.drive = drive
        self.calibration = calibration
        self._center_pattern = getattr(calibration, "center_pattern", None)
        self.profiles = dict(profiles)
        self.steer_gain = steer_gain
        self.center_tolerance = center_tolerance
        self.approach_power = approach_power
        self.turn_confirmations = turn_confirmations
        self.home_marker = home_marker
        self.uturn_direction = uturn_direction
        self._frame = None
        self._turn = None

    def observe(self):
        self._frame = None
        raw = self.inputs.sample()
        if not isinstance(raw, dict):
            raise ValueError("motion sample must be a dict")
        for key in ("stationary", "blocked", "loaded", "ramp"):
            if type(raw.get(key)) is not bool:
                raise ValueError("missing or invalid motion feedback: " + key)
        station = raw.get("station")
        aligned = raw.get("aligned", False)
        parked = raw.get("parked", False)
        turn_exit = raw.get("turn_exit")
        if (station is not None and (not isinstance(station, str) or not station)
                or type(aligned) is not bool or type(parked) is not bool
                or turn_exit not in (None, "LEFT", "RIGHT", "UTURN")):
            raise ValueError("invalid alignment, parking or turn feedback")
        pattern, error = self.calibration.read(raw.get("line"))
        track = pattern in self._tracks
        centered = track and error is not None and abs(error) <= self.center_tolerance
        if centered and self._center_pattern is not None:
            centered = self._center_pattern(pattern)
        marker = None
        if aligned and (station != self.home_marker or parked):
            marker = station
        self._frame = {
            "pattern": pattern,
            "line_visible": track,
            "branches": self._junctions.get(pattern),
            "marker": marker,
            "parking_approach": station if aligned and station == self.home_marker and not parked else None,
            "stationary": raw["stationary"],
            "blocked": raw["blocked"],
            "line_error": error if track else None,
            "centered": centered,
            "clear_floor": error is None,
            "near_station": station is not None,
            "turn_exit": turn_exit,
            "profile": self.profiles[(raw["loaded"], raw["ramp"])],
        }
        return self._frame

    def _take_frame(self):
        frame = self._frame
        self._frame = None
        if frame is None:
            self.stop()
            raise RuntimeError("motor update requires a fresh observation")
        return frame

    def follow_line(self):
        if self._turn is not None:
            self.stop()
            raise RuntimeError("line following cannot interrupt an active turn")
        frame = self._take_frame()
        if frame["blocked"] or not (frame["line_visible"] or frame["branches"]):
            self.drive.stop()
            return
        self._steer(frame)

    def _steer(self, frame, slow=False):
        profile = frame["profile"]
        limit = profile.limit
        if slow or frame["near_station"] or frame["branches"] is not None:
            limit = min(limit, self.approach_power)
        base = min(profile.follow, limit)
        correction = self.steer_gain * (frame["line_error"] or 0)
        left = max(0, min(limit, base + correction))
        right = max(0, min(limit, base - correction))
        self.drive.write(left, right)

    def begin_turn(self, direction):
        if direction not in ("LEFT", "STRAIGHT", "RIGHT", "UTURN") or self._turn is not None:
            raise ValueError("invalid direction or turn already active")
        self.stop()
        self._turn = direction
        self._departed = False
        self._forward_commanded = False
        self._exit_cleared = False
        self._turn_count = 0
        self._holding_exit = False

    def update_turn(self):
        if self._turn is None:
            return ERROR
        frame = self._take_frame()
        if frame["blocked"]:
            self.stop()
            return ERROR
        direction = self._turn
        error = frame["line_error"]
        centered = frame["centered"]
        if direction == "STRAIGHT":
            # A centered sample while stopped can be a junction-pattern dropout.
            if frame["branches"] is not None:
                self._departed = False
            elif frame["line_visible"] and self._forward_commanded and not frame["stationary"]:
                self._departed = True
            exit_ready = self._departed and centered
        else:
            if frame["clear_floor"] or (error is not None and not centered):
                self._departed = True
            witness = frame["turn_exit"]
            if self._departed and witness is None:
                self._exit_cleared = True
            if self._departed and self._exit_cleared and witness not in (None, direction):
                self.stop()
                return ERROR
            exit_ready = self._departed and self._exit_cleared and witness == direction and centered
        if exit_ready:
            self.drive.stop()
            self._forward_commanded = False
            if self._holding_exit and frame["stationary"]:
                self._turn_count += 1
            else:
                self._turn_count = 0
            self._holding_exit = True
            if self._turn_count >= self.turn_confirmations:
                self._turn = None
                return DONE
            return RUNNING
        self._turn_count = 0
        self._holding_exit = False
        if direction == "STRAIGHT":
            if frame["line_visible"] or frame["branches"]:
                self._steer(frame, slow=True)
                self._forward_commanded = True
            else:
                self.drive.stop()
                self._forward_commanded = False
        else:
            pivot = self.uturn_direction if direction == "UTURN" else direction
            power = frame["profile"].turn
            if pivot == "LEFT":
                self.drive.write(-power, power)
            else:
                self.drive.write(power, -power)
        return RUNNING

    def stop(self):
        self._frame = None
        self._turn = None
        self.drive.stop()
