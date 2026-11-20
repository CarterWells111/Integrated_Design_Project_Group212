"""Opt-in motion ports around caller-created, non-blocking IO providers."""


def _with_line_readings(feedback, line):
    sample = feedback.sample()
    if not isinstance(sample, dict) or "line" in sample:
        raise ValueError("motion feedback must be a dict without a line field")
    frame = dict(sample)
    frame["line"] = tuple(line)
    return frame


class AnalogMotionInputs:
    """Combine ordered ADC samples with fresh caller-supplied motion feedback.

    The feedback provider returns a dict on each sample. Motion validates its
    fields; this port owns only the raw line readings. The caller supplies the
    ADCs and feedback provider after checking wiring and isolation.
    """

    def __init__(self, adcs, feedback):
        self._adcs = tuple(adcs)
        if not self._adcs:
            raise ValueError("provide at least one line ADC")
        self._feedback = feedback

    def sample(self):
        line = []
        for adc in self._adcs:
            value = adc.read_u16()
            if type(value) is not int or not 0 <= value <= 65535:
                raise ValueError("line ADC must return integer counts in 0..65535")
            line.append(value)
        return _with_line_readings(self._feedback, line)


class DigitalMotionInputs:
    """Read four caller-created digital pins in front, rear, left and right order."""

    def __init__(self, pins, feedback):
        self._pins = tuple(pins)
        if len(self._pins) != 4:
            raise ValueError("provide four digital line inputs in front, rear, left and right order")
        self._feedback = feedback

    def sample(self):
        line = []
        for pin in self._pins:
            value = pin.value()
            if type(value) is not int or value not in (0, 1):
                raise ValueError("digital line input must return 0 or 1")
            line.append(value)
        return _with_line_readings(self._feedback, line)


class DirectionPwmMotor:
    """Convert signed commands to PicoBot direction and PWM outputs."""

    def __init__(self, direction, pwm):
        self._direction = direction
        self._pwm = pwm
        self._reverse = None
        self._pwm.duty_u16(0)

    def write(self, command):
        if type(command) not in (int, float) or not -1 <= command <= 1:
            raise ValueError("motor command must be a finite number in -1..1")
        if not command:
            self._pwm.duty_u16(0)
            return
        reverse = int(command < 0)
        if reverse != self._reverse:
            self._pwm.duty_u16(0)
            self._direction.value(reverse)
            self._reverse = reverse
        self._pwm.duty_u16(int(abs(command) * 65535))


class DifferentialDrive:
    """Map normalized wheel commands to explicitly configured motor signs.

    Each motor provider accepts a signed value through write(command). Its
    hardware adapter owns electrical limits, isolation and reversal handling.
    Construction performs no I/O.
    """

    def __init__(self, left, right, left_forward_sign, right_forward_sign):
        for sign in (left_forward_sign, right_forward_sign):
            if type(sign) is not int or sign not in (-1, 1):
                raise ValueError("forward signs must be explicit integers -1 or 1")
        self._left = left
        self._right = right
        self._left_sign = left_forward_sign
        self._right_sign = right_forward_sign

    def write(self, left, right):
        for command in (left, right):
            if type(command) not in (int, float) or not -1 <= command <= 1:
                raise ValueError("motor commands must be finite numbers in -1..1")
        try:
            self._left.write(left * self._left_sign)
            self._right.write(right * self._right_sign)
        except BaseException:
            # A failed write may already have changed the motor output.
            try:
                self.stop()
            except BaseException:
                pass
            raise

    def stop(self):
        """Attempt zero on both wheels even if the first write fails."""
        try:
            self._left.write(0)
        except BaseException:
            try:
                self._right.write(0)
            except BaseException:
                pass
            raise
        self._right.write(0)
