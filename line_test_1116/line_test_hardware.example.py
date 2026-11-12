"""Local configuration template. Create line_test_hardware.py only after bench verification."""

from drivers.motion_ports import DifferentialDrive, DirectionPwmMotor
from line_test_1116.route import HOME_MARKER
from line_test_1116.track_motion import LineTestMotion
from motion import FourSensorCalibration


ENABLE_LINE_TEST = False

# Bench-confirmed DIR GPIO, PWM GPIO and vehicle-forward sign in left/right order.
DRIVE_MOTORS = ((7, 6, -1), (4, 5, 1))
DRIVE_PWM_HZ = 1000  # Frequency used in hardware_tests/test_motor.py.

# Fill all four values in front, rear, left and right order.
SENSOR_CHANNELS = (None, None, None, None)
LINE_BACKGROUND = None
LINE_WHITE = None
LINE_THRESHOLDS = None

# Use measured four-bit patterns and speed profiles keyed by (loaded, ramp).
TRACK_PATTERNS = None
JUNCTION_PATTERNS = None
SPEED_PROFILES = None
# Set steer_gain, center_tolerance, approach_power, turn_confirmations and uturn_direction.
MOTION_SETTINGS = None
# Set power, pulse_ms, timeout_ms, max_pulses and confirmations after bench checks.
SEARCH_SETTINGS = None
# Optional verified overrides. The turn timeout covers alignment and the pivot.
NAVIGATION_SETTINGS = {}


def build_drive(Pin, PWM, *, motor_config=DRIVE_MOTORS):
    """Create a drive with both PWM outputs at zero."""
    motors = []
    signs = []
    for direction_gpio, pwm_gpio, forward_sign in motor_config:
        direction = Pin(direction_gpio, Pin.OUT, value=0)
        pwm = PWM(Pin(pwm_gpio), freq=DRIVE_PWM_HZ, duty_u16=0)
        motors.append(DirectionPwmMotor(direction, pwm))
        signs.append(forward_sign)
    return DifferentialDrive(motors[0], motors[1], signs[0], signs[1])


def build_ports(clock):
    """Build the four-sensor line test from bench-verified settings and ports."""
    settings = (LINE_BACKGROUND, LINE_WHITE, LINE_THRESHOLDS, TRACK_PATTERNS,
                JUNCTION_PATTERNS, SPEED_PROFILES, MOTION_SETTINGS, SEARCH_SETTINGS)
    if (len(SENSOR_CHANNELS) != FourSensorCalibration.channel_count
            or any(channel is None for channel in SENSOR_CHANNELS)
            or any(setting is None for setting in settings)):
        raise ValueError("configure all four sensor channels, calibration, patterns, motion and search settings")
    calibration = FourSensorCalibration(LINE_BACKGROUND, LINE_WHITE, LINE_THRESHOLDS)
    inputs, drive, buttons, indicators, start_facing_east = build_hardware(clock, SENSOR_CHANNELS)
    motion = LineTestMotion(inputs, drive, calibration, TRACK_PATTERNS, JUNCTION_PATTERNS,
                            SPEED_PROFILES, clock=clock, search_settings=SEARCH_SETTINGS,
                            home_marker=HOME_MARKER, **MOTION_SETTINGS)
    return {"motion": motion, "buttons": buttons, "indicators": indicators,
            "start_facing_east": start_facing_east, "navigation_settings": NAVIGATION_SETTINGS}


def build_hardware(clock, sensor_channels):
    """Return inputs, drive, buttons, indicators and the start pose check.

    inputs: use DigitalMotionInputs with verified GPIOs and fresh motion feedback.
    drive: call build_drive(Pin, PWM) with the machine classes.
    buttons: debounced read() returning start and stop requests. A fresh
             start press is required after power-on.
    indicators: StateIndicators with isolated outputs and agreed amber policy.
    start_facing_east: callable confirming the verified starting orientation.
    """
    raise NotImplementedError("connect the bench-verified board ports before enabling")
