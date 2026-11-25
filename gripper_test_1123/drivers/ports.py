"""Small opt-in ports around already-created IO objects; no pin allocation.

These are not a board factory. Wiring/isolation, pin modes and initial levels
must be checked with electronics before supplying actual MicroPython objects.
"""


class AnalogCargoInputs:
    """Read ADC counts plus an independent digital presence observation.

    A missing presence input stays unknown; Hall neutral never implies empty.
    More complex presence sensors can implement sample() directly instead.
    """

    def __init__(self, hall_adc, presence_input, presence_active_high):
        if presence_active_high is not True and presence_active_high is not False:
            raise ValueError("presence_active_high must be explicit bool")
        self.hall_adc = hall_adc
        self.presence_input = presence_input
        self.presence_active_high = presence_active_high

    def sample(self):
        present = None
        if self.presence_input is not None:
            level = self.presence_input.value()
            if level not in (0, 1):
                raise ValueError("presence input must return 0 or 1")
            present = bool(level) == self.presence_active_high
        hall = self.hall_adc.read_u16()
        if not isinstance(hall, int) or isinstance(hall, bool) or not 0 <= hall <= 65535:
            raise ValueError("ADC must return integer counts in 0..65535")
        return present, hall


class DigitalHoldInput:
    """Optional, mechanically validated held-cargo input, not a jaw command.

    With no fitted feedback, secured() stays unknown and verification times out.
    """

    def __init__(self, held_input, active_high):
        if active_high is not True and active_high is not False:
            raise ValueError("held-cargo active_high must be explicit bool")
        self.held_input = held_input
        self.active_high = active_high

    def secured(self):
        if self.held_input is None:
            return None
        level = self.held_input.value()
        if level not in (0, 1):
            raise ValueError("held-cargo input must return 0 or 1")
        return bool(level) == self.active_high


class IsolatedIndicatorOutputs:
    """Write preconfigured isolated LED outputs with explicit active polarity.

    Break-before-make for red/green prevents both colors being commanded on
    during a polarity change. This cannot establish actual circuit isolation.
    """

    def __init__(self, red, green, amber, active_high):
        polarities = tuple(active_high)
        if len(polarities) != 3 or any(type(v) is not bool for v in polarities):
            raise ValueError("active_high must contain three explicit booleans")
        self.pins = (red, green, amber)
        self.active_high = polarities

    def _write(self, index, on):
        self.pins[index].value(int(on == self.active_high[index]))

    def write(self, red, green, amber):
        if any(type(v) is not bool for v in (red, green, amber)) or (red and green):
            raise ValueError("LED commands must be bool, with at most one color on")
        self._write(0, False)
        self._write(1, False)
        if red:
            self._write(0, True)
        elif green:
            self._write(1, True)
        self._write(2, amber)
