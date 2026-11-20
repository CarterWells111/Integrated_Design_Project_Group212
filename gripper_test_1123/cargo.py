"""Calibrated cargo classification and cooperative manipulation, without GPIO.

All distances, electrical polarity and actuator positions belong to injected
ports. Timers can reject an action; they never prove that a package was held.
"""

from interfaces import DONE, DROP, EMPTY, ERROR, NORTH, PICK, RUNNING, SOUTH, UNKNOWN


def _finite(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and value == value and value != float("inf") and value != -float("inf"))


def _positive_int(value, name):
    if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
        raise ValueError(name + " must be a positive integer")


class PolarityBands:
    """Inclusive, disjoint Hall-reading bands measured for known N/S packages.

    Units may be ADC counts or another consistent sensor unit. Neither Hall
    sign nor a neutral reading is assumed to identify a pole or an empty bay.
    """

    def __init__(self, north_low, north_high, south_low, south_high):
        if not all(_finite(v) for v in (north_low, north_high, south_low, south_high)):
            raise ValueError("Hall bands must contain finite numbers")
        if north_low > north_high or south_low > south_high:
            raise ValueError("Hall band endpoints are reversed")
        if not (north_high < south_low or south_high < north_low):
            raise ValueError("N/S Hall bands must not overlap or touch")
        self.north = (north_low, north_high)
        self.south = (south_low, south_high)

    @classmethod
    def from_samples(cls, north_samples, south_samples, margin):
        """Build bands from labelled bench samples and an explicit noise margin."""
        north = tuple(north_samples)
        south = tuple(south_samples)
        if (not north or not south or not _finite(margin) or margin < 0
                or not all(_finite(v) for v in north + south)):
            raise ValueError("provide finite N/S samples and a nonnegative margin")
        return cls(min(north) - margin, max(north) + margin,
                   min(south) - margin, max(south) + margin)

    def classify(self, present, hall):
        if present is False:
            return EMPTY  # Independent absence evidence, never a Hall deadband.
        if present is not True or not _finite(hall):
            return UNKNOWN
        if self.north[0] <= hall <= self.north[1]:
            return NORTH
        if self.south[0] <= hall <= self.south[1]:
            return SOUTH
        return UNKNOWN


class CargoRecognizer:
    """One input sample per inspect; require consecutive matching observations.

    inputs.sample() returns (present, hall), where present is True/False/None.
    None means presence is unavailable. Each returned classification consumes
    its confirmation window, so evidence is not reused for another pickup.
    """

    def __init__(self, inputs, bands, confirmations=2):
        _positive_int(confirmations, "confirmations")
        self.inputs = inputs
        self.bands = bands
        self.confirmations = confirmations
        self.reset()

    def reset(self):
        self._candidate = None
        self._count = 0

    def inspect(self):
        present, hall = self.inputs.sample()
        if present is not True and present is not False and present is not None:
            raise ValueError("presence must be True, False or None")
        result = self.bands.classify(present, hall)
        if result == UNKNOWN:
            self.reset()
            return UNKNOWN
        if result != self._candidate:
            self._candidate = result
            self._count = 0
        self._count += 1
        if self._count < self.confirmations:
            return UNKNOWN
        self.reset()
        return result


class ActionStep:
    """One symbolic actuator target with its own feedback deadline."""

    def __init__(self, target, timeout_ms):
        if not isinstance(target, str) or not target:
            raise ValueError("actuator target must be a non-empty string")
        _positive_int(timeout_ms, "step timeout_ms")
        self.target = target
        self.timeout_ms = timeout_ms


class PackageVerifier:
    """Confirm fresh secured/released observations after a movement sequence.

    inputs.secured() returns True for positively secured cargo, False for
    confirmed absence from the grabber, or None for unknown. A commanded jaw position
    alone is not secured-cargo evidence. begin() clears prior-action evidence.
    """

    def __init__(self, inputs, confirmations=2):
        _positive_int(confirmations, "verification confirmations")
        self.inputs = inputs
        self.confirmations = confirmations
        self._action = None
        self._count = 0

    def begin(self, action):
        if action not in (PICK, DROP):
            raise ValueError("verification action must be PICK or DROP")
        self._action = action
        self._count = 0

    def read_secured(self):
        """Read current payload evidence without changing action confirmation."""
        secured = self.inputs.secured()
        if secured is not True and secured is not False and secured is not None:
            raise ValueError("secured observation must be True, False or None")
        return secured

    def verify(self, action):
        if action != self._action or action not in (PICK, DROP):
            raise RuntimeError("begin verification before requesting evidence")
        secured = self.read_secured()
        if secured is (action == PICK):
            self._count += 1
        else:
            self._count = 0
        return DONE if self._count >= self.confirmations else RUNNING


class CargoController:
    """Implements Cargo using a recognizer, actuator and package verifier.

    actuator.command(target) starts one bounded movement; poll(target) returns
    RUNNING/DONE/ERROR. DONE means reached and safely held, not merely commanded.
    actuator.stop() cancels movement and safely holds; it must not open/release.
    verifier.read_secured() reads live evidence during transport and before DROP.
    verifier.begin(action) resets evidence after movement has finished;
    verifier.verify(PICK/DROP) returns RUNNING/DONE/ERROR based on evidence of
    secured cargo or successful release. Missing evidence must remain RUNNING.
    Ports must not sleep. No port is called by construction.

    holding records the verified load state. None means manipulation or
    unavailable feedback requires inspection.
    Stop/error is latched. Recovery needs checked hardware and a new instance.
    """

    def __init__(self, recognizer, actuator, verifier, clock, pick_steps,
                 drop_steps, verify_timeout_ms, inspection_max_age_ms,
                 initially_holding):
        _positive_int(verify_timeout_ms, "verify_timeout_ms")
        _positive_int(inspection_max_age_ms, "inspection_max_age_ms")
        if initially_holding is not True and initially_holding is not False:
            raise ValueError("initially_holding must be explicitly True or False")
        self.steps = {PICK: tuple(pick_steps), DROP: tuple(drop_steps)}
        for sequence in self.steps.values():
            if not sequence or not all(isinstance(step, ActionStep) for step in sequence):
                raise ValueError("PICK and DROP require non-empty ActionStep sequences")
        self.recognizer = recognizer
        self.actuator = actuator
        self.verifier = verifier
        self.clock = clock
        self.verify_timeout_ms = verify_timeout_ms
        self.inspection_max_age_ms = inspection_max_age_ms
        self.holding = initially_holding
        self.error = None
        self.cleanup_error = None
        self._halted = False
        self._status = ERROR  # No action has started.
        self._action = None
        self._inspection = UNKNOWN
        self._inspected_at = None
        self._phase = None
        self._index = 0
        self._since = None

    def begin_inspection(self):
        """Start a new stationary pickup session; discard the previous bay's data."""
        if self._halted or self._action is not None or self.holding is not False:
            raise RuntimeError("inspection requires an idle, empty, unstopped grabber")
        self.recognizer.reset()
        self._inspection = UNKNOWN
        self._inspected_at = None

    def inspect(self):
        if self._halted or self._action is not None or self.holding is not False:
            raise RuntimeError("inspection requires an idle, empty, unstopped grabber")
        try:
            self._inspection = self.recognizer.inspect()
            self._inspected_at = self.clock.now_ms()
            return self._inspection
        except Exception as exc:
            self._fault("inspection failed: " + str(exc))
            raise

    def check_holding(self):
        if self._halted or self._action is not None or self.holding is not True:
            raise RuntimeError("holding check requires a verified load and idle grabber")
        try:
            secured = self.verifier.read_secured()
            if secured is not True and secured is not False and secured is not None:
                raise ValueError("secured observation must be True, False or None")
        except Exception:
            self.holding = None
            raise
        self.holding = secured
        return secured

    def start(self, action):
        if action not in (PICK, DROP):
            raise ValueError("cargo action must be PICK or DROP")
        if self._halted or self._action is not None:
            raise RuntimeError("grabber is stopped or already active")
        now = self.clock.now_ms()
        if action == PICK:
            age = (self.clock.diff_ms(now, self._inspected_at)
                   if self._inspected_at is not None else -1)
            if (self.holding is not False or self._inspection not in (NORTH, SOUTH)
                    or age < 0 or age > self.inspection_max_age_ms):
                raise RuntimeError("PICK requires a fresh confirmed N/S inspection")
        else:
            if self.holding is not True:
                raise RuntimeError("DROP requires a verified held package")
            secured = self.check_holding()
            if secured is False:
                raise RuntimeError("payload lost before unloading")
            if secured is None:
                raise RuntimeError("payload feedback unavailable before unloading")
        self._inspection = UNKNOWN
        self._inspected_at = None
        self.recognizer.reset()
        self._action = action
        self._status = RUNNING
        self.holding = None
        self._phase = "MOVE"
        self._index = 0
        self._since = now
        try:
            self.actuator.command(self.steps[action][0].target)
        except Exception as exc:
            self._fault("actuator command failed: " + str(exc))
            raise

    def update(self):
        if self._halted or self._action is None:
            return self._status
        try:
            now = self.clock.now_ms()
            if self._phase == "MOVE":
                step = self.steps[self._action][self._index]
                if self.clock.diff_ms(now, self._since) >= step.timeout_ms:
                    return self._fault("actuator timeout: " + step.target)
                status = self.actuator.poll(step.target)
                if status == RUNNING:
                    return RUNNING
                if status != DONE:
                    return self._fault("actuator reported " + str(status))
                self._index += 1
                self._since = now
                if self._index < len(self.steps[self._action]):
                    self.actuator.command(self.steps[self._action][self._index].target)
                else:
                    self._phase = "VERIFY"
                    self.verifier.begin(self._action)
                return RUNNING
            if self.clock.diff_ms(now, self._since) >= self.verify_timeout_ms:
                return self._fault("package verification timeout: " + self._action)
            status = self.verifier.verify(self._action)
            if status == RUNNING:
                return RUNNING
            if status != DONE:
                return self._fault("package verifier reported " + str(status))
            self.holding = self._action == PICK
            self._action = None
            self._status = DONE
            return DONE
        except Exception as exc:
            return self._fault("cargo port failed: " + str(exc))

    def stop(self):
        self._halted = True
        self._status = ERROR
        self._action = None
        self._inspection = UNKNOWN
        # The hardware port must hold/support cargo; zero PWM is not universally safe.
        self.actuator.stop()

    def _fault(self, reason):
        self.error = reason
        try:
            self.stop()
        except Exception as exc:
            self.cleanup_error = str(exc)
        return ERROR
