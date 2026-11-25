"""Non-blocking indicators with caller-supplied outputs."""

from interfaces import NORTH, SOUTH

OFF = "OFF"
ON = "ON"
BLINK = "BLINK"


class AmberPolicy:
    """Explicit team policy, pending clarification of the course amber rule.

    Stopped indication must be steady: Mission stops servicing terminal states.
    Waiting and active modes may blink while their update loop is running.
    """

    def __init__(self, waiting, active, stopped):
        if waiting not in (OFF, ON, BLINK) or active not in (OFF, ON, BLINK):
            raise ValueError("waiting/active amber mode must be OFF, ON or BLINK")
        if stopped not in (OFF, ON):
            raise ValueError("stopped amber mode must be OFF or ON")
        self.waiting = waiting
        self.active = active
        self.stopped = stopped


class StateIndicators:
    """Implement the Indicators contract over outputs.write(red, green, amber).

    Output arguments are logical bools. The output adapter owns electrical
    polarity/isolation and must switch the old color off before enabling the
    new one. This controller never requests both colors together.

    Construction performs no I/O. set_state validates and applies immediately;
    update services blinking without sleeping. stop latches, retains the last
    known polarity and applies the explicit steady stopped amber policy. A new
    controller is required to restart. Output exceptions propagate to Mission;
    failed writes are never cached as successful, so shutdown can retry them.
    """

    _ACTIVE = ("GO_TO_PICKUP", "INSPECT", "PICK", "GO_TO_DEPOT", "DROP", "RETURN")
    _TERMINAL = ("DONE", "STOPPED", "FAULT")

    def __init__(self, outputs, clock, policy, blink_half_period_ms):
        if not isinstance(policy, AmberPolicy):
            raise ValueError("an explicit AmberPolicy is required")
        # Policy is a plain portable value object; validate any caller edits.
        AmberPolicy(policy.waiting, policy.active, policy.stopped)
        if (not isinstance(blink_half_period_ms, int)
                or isinstance(blink_half_period_ms, bool)
                or blink_half_period_ms <= 0):
            raise ValueError("blink_half_period_ms must be a positive integer")
        self.outputs = outputs
        self.clock = clock
        self.blink_half_period_ms = blink_half_period_ms
        # Copy the validated choices; later mutation of policy cannot alter I/O.
        self._waiting = policy.waiting
        self._active = policy.active
        self._stopped_mode = policy.stopped
        self.state = "WAIT_FOR_START"
        self.polarity = None
        self.stopped = False
        self._mode = self._waiting
        self._elapsed = 0
        self._last_tick = None
        self._written = None

    def set_state(self, state, polarity):
        if state != "WAIT_FOR_START" and state not in self._ACTIVE + self._TERMINAL:
            raise ValueError("invalid indicator state: " + str(state))
        if polarity not in (None, NORTH, SOUTH):
            raise ValueError("invalid indicator polarity: " + str(polarity))
        if self.stopped:
            raise RuntimeError("indicators are stopped; create a new controller")
        self.state = state
        self.polarity = polarity
        if state in self._TERMINAL:
            self.stopped = True
            self._select_mode(self._stopped_mode)
        elif state == "WAIT_FOR_START":
            self._select_mode(self._waiting)
        else:
            self._select_mode(self._active)
        self.update()

    def _select_mode(self, mode):
        if mode != self._mode:
            self._mode = mode
            self._elapsed = 0
            self._last_tick = None

    def update(self):
        now = self.clock.now_ms()
        if self._mode == BLINK and self._last_tick is not None:
            elapsed = self.clock.diff_ms(now, self._last_tick)
            if elapsed < 0:
                raise ValueError("indicator clock moved backwards or was not serviced in time")
            self._elapsed = ((self._elapsed + elapsed)
                             % (2 * self.blink_half_period_ms))
        self._last_tick = now
        amber = (self._mode == ON or
                 (self._mode == BLINK and self._elapsed < self.blink_half_period_ms))
        desired = (self.polarity == NORTH, self.polarity == SOUTH, amber)
        if desired != self._written:
            # A partially failed adapter write leaves physical state unknown.
            self._written = None
            self.outputs.write(*desired)
            self._written = desired

    def stop(self):
        self.stopped = True
        if self.state not in self._TERMINAL:
            self.state = "STOPPED"
        self._select_mode(self._stopped_mode)
        self.update()
