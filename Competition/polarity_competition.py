"""Four-rack mission that delivers each box by magnetic polarity.

Planning layer only: line following, pivots, bay links, pickup turnaround,
ramp, loading entry and home return all reuse the existing Competition code.

For each rack (A lower, B lower, A upper, B upper, in that order):
- read the DRV5055 Hall sensor at each bay end; pick up at the first magnet;
- north -> a free loading area on the left (Loading 1/2),
  south -> a free loading area on the right (Loading 3/4);
- a lower-rack box for the other side is carried down its aisle, along the
  bottom line through home and into the other aisle;
- after A lower, enter B lower on the fourth left marker from the A side,
  or turn right out of a south dropoff and count from that unloading spur.
"""

try:
    from . import route_common as common
    from . import a_lower_test, a_upper_test, b_lower_test, b_upper_test
    from . import first_competition as mission_module
except ImportError:
    import route_common as common
    import a_lower_test, a_upper_test, b_lower_test, b_upper_test
    import first_competition as mission_module

core = common.core
POLARITY_REVISION = "polarity-competition-v66"

# DRV5055 Hall sensor on GP26 (ADC0, header pin 31). About 1.9 V with no magnet;
# north raises the voltage, south lowers it.
HALL_GPIO = 26
HALL_THRESHOLD_V = 0.050
HALL_THRESHOLD_UPPER_V = 0.050
# Upper racks: past the bay line end the fronts soon see the loading-bay surface, so
# the dark gap is short. Take the first dark reading as the line end (26 Nov).
UPPER_SPUR_END_CONFIRMATIONS = 1
# Optional: once armed, either front sensor going off ends the upper bay line. Off:
# the robot is often slightly crooked on the line with one front off (26 Nov).
UPPER_END_ON_ONE_FRONT = False
# Upper racks: front-right alone on the line (front-left off) for this long counts as
# the bay end, then the usual Hall read / reverse follows (26 Nov).
UPPER_RIGHT_ONLY_END_MS = 3000
# Upper bay lines are short: A3U gave only ~750 ms on the line, under the 800 ms
# PICKUP_SPUR_MIN_MS, so its end never counted (26 Nov). Upper racks arm sooner.
UPPER_SPUR_MIN_MS = 400
# Upper descent home: count the box-edge and baseline crossings when each side sensor
# lights within this many readings of the other (the robot comes off the ramp at an
# angle, so both sides are rarely on together; 26 Nov).
DESCENT_PAIR_WINDOW_SAMPLES = core.MAIN_LINE_PAIR_WINDOW_MS // core.POLL_MS
# Coming down the ramp the line crosses the start box's top edge, then reaches the
# bottom line through the middle of the box, where it turns. Turning at the first
# crossing followed the box edge instead (26 Nov), so keep the two-crossing sequence.
DESCENT_TURN_AT_FIRST_CROSSING = False
# On direct descent from bay 1 there are no return rows to count. The box edge
# may already be under the side sensors when that descent starts.
BOX_EDGE_COUNTS_IN_PROGRESS = True
# After the home pivot the robot is still inside the start box: cross the box's side
# edge again before looking for the outer corner (26 Nov: it turned left too early).
EXIT_BOX_EDGE_BEFORE_CORNER = True
# Along the bottom line to the other aisle (lower cross-over AND the way back from an upper rack):
# ignore the side sensors this long after the pivot onto it. The real corner is much further on (30 Nov: a line met
# 1.7 s after the pivot was taken for the corner and the robot turned into the wrong bay;
# the same on the upper return, where a line met 1.75 s after the home base pivot, right after
# the start box edge, was taken for the corner and the real corner was handled by line recovery).
OUTER_CORNER_IGNORE_MS = 2000
# A corner (side sensor on, both fronts dark) only counts if no side sensor was on for this
# long before it: loading and rack branches are close together, the corner is not
# (30 Nov: after leaving A4L the robot drifted off the aisle, a side sensor re-found the
# same line 0.8 s after the last branch, and that was taken for the bottom corner).
CORNER_SIDE_QUIET_MS = 1500
# After the dropoff exit the robot can be off the line (30 Nov: it veered away at 0.6 power
# with no correction). TO_HOME_CORNER has no line recovery because the fronts go dark at the
# corner, but the corner is far away, so for this long after the leg starts a lost line is
# recovered by pivoting back towards the side it was last seen on. Not yet verified.
HOME_LEG_RECOVERY_MS = 2500
# Arriving home along the bottom line the robot can meet the single-side marker (1110 / 1101)
# BEFORE the both-sides crossing. The route only accepted crossing-then-marker, so it drove
# past home and took the far corner for home (30 Nov, 15.5 s leg instead of about 5 s). Home is
# now accepted when the crossing follows a confirmed marker within this long; and the leg is
# stopped, not left to cross the field, if neither is found within FINISH_LEG_MAX_MS.
FINISH_MARKER_WINDOW_MS = 2000
FINISH_LEG_MAX_MS = 10000
# Main-line following at full power: keep the full left/right difference the steering asks
# for by slowing the inner wheel instead of clipping the outer one at 1.0. With the clip a
# correction of 0.12 became only 0.11 and the robot left the line (30 Nov).
MAIN_STEER_KEEPS_DIFFERENCE = True
# On the way down the ramp line ends at the home baseline before the side sensors reach
# it. Drive straight when the fronts go dark there instead of pivoting to recover the
# line (26 Nov: it spun back and forth and never turned).
DESCENT_STAGES = ("TO_BOX_EDGE", "BOX_RETURN_CLEAR", "TO_RAMP_BASE")
# Upper rows down to the ramp and the descent: firmer steering (26 Nov: with the box
# held it rode the left edge at the full 0.12 correction for over a second, lost the
# line and the recovery pivot never found it). Wheels capped at 1.0.
UPPER_DESCENT_STEER = 0.20
UPPER_DESCENT_STEER_STAGES = ("COUNT_DOWN_ROWS",) + DESCENT_STAGES
HALL_SAMPLES = 16
HALL_VREF = 3.3
# The sensor only sees a box within a few cm (25 Nov). At each bay end, drive this
# much further in, stop and read, then back up the same amount before carrying on.
HALL_APPROACH_MS = 200
HALL_SETTLE_MS = 100
# North -> left side (A aisle), south -> right side (B aisle).
POLARITY_SIDE = {"N": "A", "S": "B"}
# Gripper open angle for this mission (smaller angles open the claw wider).
POLARITY_GRIPPER_OPEN_DEG = 180
# Close angle (bigger = tighter): 191, 194 and 198 were too loose (26 Nov).
POLARITY_GRIPPER_CLOSED_DEG = 201
# Carrying a box: tilt only 5 degrees up from down (15 -> 10), not fully up to 0 (26 Nov).
POLARITY_TILT_CARRY_DEG = 10
# Turning 180 with a box can be slow: 25 Nov run timed out partway round at 8 s.
POLARITY_TURN_180_TIMEOUT_MS = 12000
# Upper racks: 0.60 stalled at the foot of the ramp (25 Nov). Must stay <= 1 - ONE_SIDE_STEER.
POLARITY_RAMP_DUTY = 0.80
# Going up the ramp only: full power (26 Nov). Wheels are capped at 1.0, so steering
# slows the inner wheel. Upper rows and the descent keep POLARITY_RAMP_DUTY.
RAMP_CLIMB_DUTY = 1.0
GREEN_LOST_RIGHT_BOOST = 0.10  # Duty points added to the forward line-search command.
RAMP_CLIMB_STAGES = ("AU1_LOCK", "BOX_DEPART", "BOX_EXIT_CROSS", "BOX_EXIT_CLEAR")
# Main-aisle line following (outbound, branch counting, return home) at full power
# (26 Nov; was core.MAIN_FOLLOW_DUTY 0.85). Wheels capped at 1.0. Pivots, bay links,
# reverses, bay entry, Hall reads and dropoff keep their tuned speeds and timings.
POLARITY_MAIN_DUTY = 1.0
# Max-speed trial (26 Nov): every drive speed at 1.0 on the vehicle -- line following,
# pivots, reverses, ramp. Applied only by the button entry (tests keep the tuned
# speeds). Timings are unchanged, so timed moves cover more distance. Set False to
# return to the tuned speeds.
MAX_SPEED_MODE = False  # 26 Nov: full-speed trial overturned pivots and did not work; tuned speeds.
# ...except pivots: 1.0 overturned (26 Nov). A little faster than the tuned 0.60.
MAX_MODE_PIVOT_DUTY = 0.70


def apply_max_speed():
    """Set all drive speeds to 1.0 for this run (wheel commands are capped at 1.0)."""
    global POLARITY_RAMP_DUTY
    for name in ("FOLLOW_DUTY", "RIGHT_FOLLOW_DUTY", "MAIN_FOLLOW_DUTY",
                 "REVERSE_DUTY", "BAY_LINK_REVERSE_DUTY", "HOME_RESET_REVERSE_DUTY",
                 "STRAIGHT_REVERSE_DUTY"):
        setattr(core, name, 1.0)
    core.PIVOT_DUTY = MAX_MODE_PIVOT_DUTY
    core.PHYSICAL_PIVOT_DUTY = MAX_MODE_PIVOT_DUTY  # The drive applies this to every pivot.
    POLARITY_RAMP_DUTY = 1.0
MAIN_LINE_STAGES = ("DEPART", "TO_FIRST_CORNER", "COUNT_FIRST", "COUNT_NEXT", "COUNT_LOADING",
                    "TO_OUTER_CORNER", "COUNT_OUTER_LOADING", "TO_HOME_CORNER", "TO_FINISH",
                    "TO_CROSS_CORNER", "TO_REENTRY_CORNER")
# Upper racks: the pivot out of the bay after a pickup stopped short (25 Nov).
UPPER_PICKUP_EXIT_EXTRA_MS = 150
# Empty upper-rack exits use the second line and keep turning briefly past it.
AU_EXIT_EXTRA_MS = 150
AU_EXIT_LINE = 2
# Reversing out of an upper bay: each wheel keeps reversing until its own side sensor
# sees the centre line, so the robot squares up on it (26 Nov: it stopped as soon as
# one side touched the line while crooked, short of the centre line).
UPPER_EXIT_SQUARE_UP = True
# Once one side is on the line the other wheel gets its own time to square up; the
# reverse itself can use almost all of REVERSE_TIMEOUT_MS (26 Nov: 3.85 s of 4 s).
# If the other side still has not arrived, carry on to the advance and pivot.
UPPER_EXIT_SQUARE_UP_MS = 1500
# The reverse out of an upper bay takes about 4 s with a box (26 Nov: 3.85 s, then
# over 4 s from A3U and stopped still in the bay), so it gets longer than the core 4 s.
UPPER_EXIT_REVERSE_TIMEOUT_MS = 7000
# Start/stop push button: GP22 (pin 29) to GND (pin 28), active low.
BUTTON_GPIO = 22
BUTTON_DEBOUNCE_MS = 50
# Traffic light: TSOP4838 IR receiver on GP14 (header pin 19), active low. The green
# light sends ~160 ms of IR about once a second (bench, 24 Nov), so "green" means an
# IR edge within the last IR_GREEN_HOLD_MS. Upper rounds wait for green before the ramp.
IR_GPIO = 14
IR_GREEN_HOLD_MS = 1200
# While waiting for the traffic light, tilt 10 degrees up from down (15) so the IR
# receiver faces the light (26 Nov). Tilted back down before driving.
IR_TILT_DEG = 5
# Round order (26 Nov): both lower racks first, then the upper racks:
# A lower -> B lower -> A upper -> B upper. Values index ROUTE_BASES.
ROUND_ROUTES = (0, 2, 1, 3)
UPPER_ROUND_INDEXES = (2, 3)  # Rounds 3 and 4 (A upper, B upper) go up the ramp.
# Both upper rounds (A upper, then B upper mirrored) start from the home pivot straight up the
# ramp: no reverse into the box, wait for the green light, 5 s lock that ignores side lines.
FROM_RAMP_ROUNDS = (2, 3)
# Upper rounds wait for the traffic light's green IR (receiver fixed, 26 Nov). Set False
# to fall back to a fixed RAMP_WAIT_MS wait.
USE_IR_TRAFFIC_LIGHT = True
RAMP_WAIT_MS = 5000
# Indicator LEDs (active high, schematic sheet 1): red GP17, green GP27, amber GP28.
# Amber flashes for the whole run; red while carrying a north box, green while
# carrying a south box (pickup until the dropoff sequence completes).
RED_LED_GPIO = 17
GREEN_LED_GPIO = 27
AMBER_LED_GPIO = 28
AMBER_FLASH_MS = 500  # on for this long, then off for this long
# Lower racks: while driving forward into each bay, run one wheel this much faster
# (split evenly). A lower steers right (left wheel faster, 26 Nov); B lower mirrors it
# and steers left (right wheel faster).
A_LOWER_BAY_RIGHT_BIAS = 0.10
# Upper racks: A upper needs the right wheel 0.15 faster driving into its bays (steer
# left, 26 Nov). B upper uses the A-lower forward trim.
A_UPPER_BAY_LEFT_BIAS = 0.15
# Left-minus-right wheel difference while driving into each bay (SPUR_IN), per rack.
# B lower has no bias: it is back to the original (30 Nov, "B lower was working before the A mirror").
BAY_ENTRY_BIAS = {"A lower": A_LOWER_BAY_RIGHT_BIAS, "B lower": 0,
                  "A upper": -A_UPPER_BAY_LEFT_BIAS, "B upper": A_LOWER_BAY_RIGHT_BIAS}
# A lower and B upper share this extra straight travel between adjacent bays.
A_LOWER_BAY_LINK_EXTRA_MS = 100
# A6L is the last bay of the rack, so the loaded 180 sweeps fewer neighbouring lines than
# bays 2-5 (which need 4 front contacts) and A1L (1). On 30 Nov the 4th contact was the
# bay line facing back in: the robot spun about 360 and drove into the bay. Contact timing
# in that log (start, then own line at half the time to the 4th) puts the own line at the
# 3rd contact, as B6L (3) already does. Not yet confirmed on the vehicle.
A6L_PICKUP_TURN_CONTACTS = 3
# Loaded 180 turn out of an A lower bay, by bay number: bay 1 stops on the first line, the end bay
# on the 3rd, the others on the 4th contact. B2L through B6L keep their original count (3).
LOWER_PICKUP_TURN_CONTACTS = {1: 1, 6: A6L_PICKUP_TURN_CONTACTS}
LOWER_PICKUP_TURN_DEFAULT = 4
# Whole-run trace (30 Nov: the last 96 lines lost the start of the turn that went wrong).
# Every event is kept with its time; sample lines (100 ms) are kept when something changed
# or every ROUTE_TRACE_KEEPALIVE_MS, newest ROUTE_TRACE_MAX_SAMPLES.
ROUTE_TRACE_INTERVAL_MS = 100
ROUTE_TRACE_MAX_SAMPLES = 600
ROUTE_TRACE_MAX_EVENTS = 400
ROUTE_TRACE_KEEPALIVE_MS = 500
ROUTE_TRACE_FILE = "last_route.log"
# The last few long runs are kept (newest first: last_route.log, prev_route.log,
# prev2_route.log, prev3_route.log) so a short second press does not overwrite the run being
# investigated (30 Nov). A trace under ROUTE_TRACE_KEEP_MIN_BYTES is not worth keeping.
ROUTE_TRACE_PREVIOUS = "prev_route.log"
ROUTE_TRACE_HISTORY = ("prev_route.log", "prev2_route.log", "prev3_route.log")
ROUTE_TRACE_KEEP_MIN_BYTES = 6000
# Set by run_button_mission: saves the trace so far. Called while the robot is stationary (a
# round has ended, or it waits for the green light) so a power reset later in the run still
# leaves the log up to that point (30 Nov: a reset lost the whole run).
TRACE_FLUSH = None
# Set True only for a bench run with the USB cable read by a host (mpremote): every kept
# event and sample is also printed live. Off in the competition: a print can stall the loop.
LIVE_TRACE_PRINT = False


def flush_trace():
    if TRACE_FLUSH is not None:
        try:
            TRACE_FLUSH()
        except Exception:
            pass
SIDE_LOADINGS = {"A": ("Loading 1", "Loading 2"), "B": ("Loading 3", "Loading 4")}


class HallSensor:
    """Average ADC readings; classify against the no-magnet baseline."""

    def __init__(self, adc, threshold_v=HALL_THRESHOLD_V, samples=HALL_SAMPLES):
        self.adc = adc
        self.threshold_v = threshold_v
        self.samples = samples
        self.baseline = None

    def volts(self):
        total = 0
        for _ in range(self.samples):
            total += self.adc.read_u16()
        return total * HALL_VREF / (65535 * self.samples)

    def calibrate(self):
        """Call with no box near the sensor."""
        self.baseline = self.volts()
        return self.baseline

    def classify(self, threshold_v=None):
        """Return ("N" | "S" | None, volts)."""
        if self.baseline is None:
            raise ValueError("Calibrate the Hall sensor before classifying")
        threshold = self.threshold_v if threshold_v is None else threshold_v
        volts = self.volts()
        change = volts - self.baseline
        if change >= threshold:
            return "N", volts
        if change <= -threshold:
            return "S", volts
        return None, volts


class _HallApproach:
    """Forward a little past the line end, read the Hall sensor, back up again."""

    def __init__(self, controller, now):
        self.controller = controller
        self.started = now
        self.phase = "FORWARD"
        self.label = "HALL APPROACH"
        self.reverse_powered = False

    def step(self, drive, clock, now, pattern, output):
        elapsed = clock.diff_ms(now, self.started)
        if self.phase == "FORWARD":
            if elapsed < HALL_APPROACH_MS:
                drive.write(core.FOLLOW_DUTY, core.RIGHT_FOLLOW_DUTY)
                return None
            self.phase, self.started, self.label = "SETTLE", now, "HALL READ"
            drive.stop()
            return None
        if self.phase == "SETTLE":
            drive.stop()
            if elapsed < HALL_SETTLE_MS:
                return None
            self.controller.hall_reading = self.controller.hall.classify(
                threshold_v=self.controller.hall_threshold())
            polarity, volts = self.controller.hall_reading
            self.controller._hall_status("read %.3f V: %s" % (volts, polarity or "no magnet"))
            self.phase, self.started, self.label = "BACK", now, "HALL BACK"
            return None
        if elapsed < HALL_APPROACH_MS:
            drive.write(-core.REVERSE_DUTY, -core.REVERSE_DUTY)
            self.reverse_powered = True
            return None
        # Hand over to the original bay-end decision (pick up or next bay).
        self.controller.action = None
        return self.controller._decide_spur_end(now, self.reverse_powered)


class _LoadedUpperPivot(core._Pivot):
    """Advance and pause, then spin for a fixed time before resuming forward drive."""

    SPIN_MS = 1650

    def __init__(self, now):
        core._Pivot.__init__(self, "LEFT", now, axle_ms=common.AU_EXIT_FORWARD_MS)
        self.spin_started = None

    def step(self, drive, clock, now, pattern, output):
        if self.spin_started is None:
            if clock.diff_ms(now, self.started) < self.axle_ms + core.PIVOT_STOP_MS:
                return core._Pivot.step(self, drive, clock, now, pattern, output)
            self.spin_started = now  # First tick that actually commands the wheels to spin.
        elapsed = clock.diff_ms(now, self.spin_started)
        if elapsed < self.SPIN_MS:
            self._spin(drive)
            return None
        output("Upper loaded turn: timed spin complete, forward at %d ms" % elapsed)
        return "DONE"


class _UpperExit(common._UpperAExit):
    """Square up on the centre line and advance before the return pivot; B mirrors A."""

    def __init__(self, now, loaded=True, mirrored_right_boost=0):
        common._UpperAExit.__init__(self, now)
        self.loaded = loaded
        self.mirrored_right_boost = mirrored_right_boost
        self.left_samples = 0
        self.right_samples = 0
        self.left_done = False
        self.right_done = False
        self.first_side_at = None

    def step(self, drive, clock, now, pattern, output):
        if UPPER_EXIT_SQUARE_UP and self.samples < core.MARKER_CONFIRMATIONS:
            if self.first_side_at is None and (
                    clock.diff_ms(now, self.started) >= UPPER_EXIT_REVERSE_TIMEOUT_MS):
                return "A upper reverse timed out before main-line confirmation; stopped"
            if (self.first_side_at is not None
                    and clock.diff_ms(now, self.first_side_at) >= UPPER_EXIT_SQUARE_UP_MS):
                drive.stop()
                self.samples = core.MARKER_CONFIRMATIONS
                output("Upper exit: one side on the centre line; square-up time up, turning")
                return None
            left, right = pattern[2], pattern[3]
            self.left_samples = self.left_samples + 1 if left else 0
            self.right_samples = self.right_samples + 1 if right else 0
            self.left_done = self.left_done or self.left_samples >= core.MARKER_CONFIRMATIONS
            self.right_done = self.right_done or self.right_samples >= core.MARKER_CONFIRMATIONS
            if self.first_side_at is None and (self.left_done or self.right_done):
                self.first_side_at = now
            if self.left_done and self.right_done:
                drive.stop()
                self.samples = core.MARKER_CONFIRMATIONS  # Squared up: advance and pivot next.
                output("Upper exit: both side sensors on the centre line")
            elif self.mirrored_right_boost:
                # B mirrors this action: its logical left wheel is the vehicle's right wheel.
                base = core.REVERSE_DUTY if self.left_done or self.right_done else core.STRAIGHT_REVERSE_DUTY
                core.write_reverse_duties(drive, 0 if self.left_done else -min(1, base + self.mirrored_right_boost),
                                          0 if self.right_done else -base)
            else:
                drive.write(0 if self.left_done else -core.REVERSE_DUTY,
                            0 if self.right_done else -core.REVERSE_DUTY)
            return None
        if self.pivot is None and self.samples >= core.MARKER_CONFIRMATIONS:
            if self.loaded:
                self.pivot = _LoadedUpperPivot(now)
            else:
                self.pivot = core._Pivot("LEFT", now, axle_ms=common.AU_EXIT_FORWARD_MS,
                                         line_number=AU_EXIT_LINE,
                                         merge_ms=core.TURN_180_MERGE_MS,
                                         timeout_ms=core.TURN_180_TIMEOUT_MS)
        return common._UpperAExit.step(self, drive, clock, now, pattern, output)


class _PairCrossingGate:
    """A fresh crossing: both sides clear, then each side lit within the window."""

    def __init__(self, window=None):
        self.window = DESCENT_PAIR_WINDOW_SAMPLES if window is None else window
        self.armed = False
        self.clear = 0
        self.tick = 0
        self.left_at = None
        self.right_at = None

    def observe(self, pattern):
        self.tick += 1
        left, right = pattern[2:]
        if not (left or right):
            self.clear = min(self.clear + 1, core.SIDE_CONFIRMATIONS)
            if self.clear == core.SIDE_CONFIRMATIONS:
                self.armed = True
                self.left_at = self.right_at = None
            return False
        self.clear = 0
        if not self.armed:
            return False
        if left:
            self.left_at = self.tick
        if right:
            self.right_at = self.tick
        if (self.left_at is not None and self.right_at is not None
                and abs(self.left_at - self.right_at) <= self.window):
            self.armed = False
            self.left_at = self.right_at = None
            return True
        return False


class _RecordingDrive:
    """Pass commands through and remember the latest wheel commands and pivot."""

    def __init__(self, drive):
        self.drive = drive
        self.last = (0, 0)
        self.last_pivot = None

    def write(self, left, right):
        self.drive.write(left, right)
        self.last = (left, right)
        if left * right < 0:
            self.last_pivot = (left, right)

    def write_reverse_duties(self, left, right):
        core.write_reverse_duties(self.drive, left, right)
        self.last = (left, right)

    def stop(self):
        self.drive.stop()
        self.last = (0, 0)

    def __getattr__(self, name):
        return getattr(self.drive, name)


class _BiasDrive:
    """Add +bias/2 to the left wheel and -bias/2 to the right, clamped to -1..1."""

    def __init__(self, drive, bias):
        self.drive = drive
        self.half = bias / 2

    def write(self, left, right):
        self.drive.write(max(-1, min(1, left + self.half)), max(-1, min(1, right - self.half)))

    def stop(self):
        self.drive.stop()

    def __getattr__(self, name):
        return getattr(self.drive, name)


class _KeepDifferenceDrive:
    """Clamp to 1.0 by lowering both wheels together, so left minus right is unchanged."""

    def __init__(self, drive, bias=0):
        self.drive = drive
        self.half_bias = bias / 2

    def write(self, left, right):
        left += self.half_bias
        right -= self.half_bias
        excess = max(left, right, 1.0) - 1.0
        self.drive.write(max(-1, left - excess), max(-1, right - excess))

    def stop(self):
        self.drive.stop()

    def __getattr__(self, name):
        return getattr(self.drive, name)


class _ExtraTurn:
    """Run an action ending in a pivot, then keep pivoting the same way for extra_ms."""

    def __init__(self, action, extra_ms):
        self.action = action
        self.extra_ms = extra_ms
        self.done_at = None
        self.recorder = None

    @property
    def label(self):
        return self.action.label + (" EXTRA" if self.done_at is not None else "")

    def step(self, drive, clock, now, pattern, output):
        if self.recorder is None or self.recorder.drive is not drive:
            self.recorder = _RecordingDrive(drive)
        if self.done_at is None:
            result = self.action.step(self.recorder, clock, now, pattern, output)
            if result != "DONE" or self.extra_ms <= 0 or self.recorder.last_pivot is None:
                return result
            self.done_at = now
        if clock.diff_ms(now, self.done_at) >= self.extra_ms:
            return "DONE"
        drive.write(*self.recorder.last_pivot)
        return None


def _side_geometry(side):
    """Aisle attributes the existing controller uses after pickup."""
    inward = "RIGHT" if side == "A" else "LEFT"
    return {"rack": side, "outer_aisle": "LEFT_LOWER" if side == "A" else "RIGHT_LOWER",
            "outer_inward": inward, "home_corner": common.opposite(inward)}


class PolarityMixin:
    """Choose pickup bay and delivery side from the Hall sensor."""

    def _polarity_init(self, hall, free):
        self.hall = hall
        self.free = free
        self.polarity = None
        self.delivery_side = None
        self.green_ramp_departure = False
        self.green_loss_started = None
        self.b_upper_exit_departure = False
        self.baseline_left_search_ms = None
        self.cross = False
        self.hall_reading = None
        self.delivered = False

    def _set_side(self, side):
        for name, value in _side_geometry(side).items():
            setattr(self, name, value)

    def _begin(self, action, next_stage):
        if self.upper and self.stage == "TO_RAMP_BASE" and next_stage == "TO_OUTER_CORNER":
            action.axle_ms = 500  # Advance onto the box baseline before either delivery turn.
        elif (self.upper and self.stage == "SPUR_EXIT" and self.pickup_commanded
                and next_stage in ("COUNT_DOWN_ROWS", "TO_BOX_EDGE")):
            action = _ExtraTurn(action, UPPER_PICKUP_EXIT_EXTRA_MS)
        elif (self.upper and self.profile["rack"] == "B" and self.stage == "SPUR_IN"
              and self.pickup_commanded and next_stage == "SPUR_EXIT"):
            # B upper mirrors A upper after a pickup: grip, reverse to the centre line,
            # advance, then confirm the timed pivot (RIGHT via the mirror).
            node = action
            while node is not None and not hasattr(node, "motion_factory"):
                node = getattr(node, "action", None) or getattr(node, "then", None)
            if node is not None:
                node.motion_factory = lambda started: _UpperExit(started, mirrored_right_boost=0.10)
                next_stage = "COUNT_DOWN_ROWS" if self.bay > 1 else "TO_BOX_EDGE"
        elif (self.upper and self.profile["rack"] == "A" and self.stage == "SPUR_IN"
              and self.pickup_commanded and next_stage in ("COUNT_DOWN_ROWS", "TO_BOX_EDGE")):
            # A-upper exit: grip, reverse to the centre line, advance, pivot LEFT.
            grip = getattr(action, "then", action)  # Unwrap a forward approach.
            if getattr(grip, "motion_factory", None) is common._UpperAExit:
                grip.motion_factory = _UpperExit
        common.RouteController._begin(self, action, next_stage)

    def _bay_link(self, side, now):
        action = common.RouteController._bay_link(self, side, now)
        if self.profile["name"] in ("A lower", "B upper") and A_LOWER_BAY_LINK_EXTRA_MS:
            link = getattr(action, "link", action)  # Unwrap a trim wrapper if present.
            if not isinstance(link, core._BayLink):
                link = action
            link.forward_ms += A_LOWER_BAY_LINK_EXTRA_MS
            if link.forward_ms >= core.BAY_LINK_FORWARD_TIMEOUT_MS:
                raise ValueError("%s bay-link advance exceeds its timeout" % self.profile["name"])
            self.output("%s: bay-link advance %d ms" % (self.profile["name"], link.forward_ms))
        return action

    def _hall_status(self, status):
        self.output("Hall bay %s | baseline %.3f V | %s" % (
            self.slots[self.bay - 1], self.hall.baseline, status))

    def _decide_spur_end(self, now, reversing):
        result = common.RouteController._at_spur_end(self, now, reversing)
        if (self.upper and self.bay == 6 and not self.pickup_commanded
                and self.next_stage == "SPUR_EXIT" and self.terminal is None):
            # Empty upper rack: the lower-rack 180 turn counts the wrong lines on the
            # upper crossroads and spun 360 (26 Nov). Use the upper reverse-to-centre-
            # line exit instead (mirrored for B), with the extra turn.
            exit_action = self._reflect(_UpperExit(now, loaded=False), self.spur_side == "RIGHT")
            self.action = _ExtraTurn(exit_action, AU_EXIT_EXTRA_MS)
            self.next_stage = "COUNT_DOWN_ROWS"
            self.drive.stop()
            self.output("Empty upper rack: reverse to the centre line, then turn to the ramp")
        return result

    def _observe_spur_end(self, pattern, now):
        if self.upper and UPPER_RIGHT_ONLY_END_MS:
            if tuple(pattern[:2]) == ((0, 1) if self.profile["rack"] == "A" else (1, 0)):
                if getattr(self, "right_only_since", None) is None:
                    self.right_only_since = now
                elif self.clock.diff_ms(now, self.right_only_since) >= UPPER_RIGHT_ONLY_END_MS:
                    self.right_only_since = None
                    self.output("Upper bay: front-%s only for %d ms; treating as the bay end" % (
                        "right" if self.profile["rack"] == "A" else "left", UPPER_RIGHT_ONLY_END_MS))
                    self.drive.stop()
                    return True
            else:
                self.right_only_since = None
        if (self.upper and not (pattern[0] or pattern[1]) and not self.spur_end_armed
                and self.spur_pair_seen and self.spur_visible_ms >= UPPER_SPUR_MIN_MS):
            self.spur_end_armed = True  # Short upper bay line: enough on-line travel.
        result = common.RouteController._observe_spur_end(self, pattern, now)
        if (self.upper and UPPER_END_ON_ONE_FRONT and result is None
                and self.spur_end_armed and not (pattern[0] and pattern[1])):
            self.drive.stop()
            return True
        if (self.upper and result is False
                and self.end_samples >= UPPER_SPUR_END_CONFIRMATIONS):
            return True
        return result

    def _reset(self, now):
        common.RouteController._reset(self, now)
        if self.upper:
            self.crossing = _PairCrossingGate()

    def hall_threshold(self):
        if self.upper:
            return HALL_THRESHOLD_UPPER_V
        return self.profile.get("hall_threshold_v", HALL_THRESHOLD_V)

    def _at_spur_end(self, now):
        self._hall_status("triggered; awaiting reading")
        self.hall_reading = None
        self._begin(_HallApproach(self, now), self.stage)
        return None

    def _detect(self, name):
        polarity, volts = self.hall_reading or self.hall.classify(threshold_v=self.hall_threshold())
        self.output("%s Hall %.3f V (baseline %.3f V): %s" % (
            name, volts, self.hall.baseline,
            {"N": "NORTH", "S": "SOUTH"}.get(polarity, "no magnet")))
        if polarity is None:
            return False
        side = POLARITY_SIDE[polarity]
        if not self.free[side]:
            side = "B" if side == "A" else "A"
        free = self.free[side]
        if not free:
            self.output("All loading areas occupied; leaving this box")
            return False
        # Prefer this rack's usual (tested) loading area if it is on that side and free.
        destination = self.profile["destination"] if self.profile["destination"] in free else free[0]
        self.polarity = polarity
        self.delivery_side = side
        self.destination = destination
        if self.upper:
            self._set_side(side)
        elif side != self.rack:
            self.cross = True
        self.output("Pick %s at %s -> %s%s" % (
            {"N": "NORTH", "S": "SOUTH"}[polarity], name, destination,
            " (cross to the other side via home)" if self.cross else ""))
        return True

    def _stage(self, stage, now):
        # Search time is tracked only along the baseline after turning towards the B aisle.
        self.baseline_left_search_ms = (0 if self.upper and self.stage == "TO_RAMP_BASE"
                                        and stage == "TO_OUTER_CORNER" and self.outer_inward == "LEFT" else None)
        self.b_upper_exit_departure = (self.stage == "SPUR_IN" and self.profile["name"] == "B upper"
                                       and self.pickup_commanded and stage in ("COUNT_DOWN_ROWS", "TO_BOX_EDGE"))
        if stage == "TO_BOX_EDGE" and DESCENT_TURN_AT_FIRST_CROSSING:
            stage = "TO_RAMP_BASE"  # Turn at the first crossing on the way down.
        if stage == "SPUR_IN" and self.hall is not None:
            self._hall_status("entered; awaiting line end")
        if stage == "COUNT_LOADING":
            if self.cross:
                stage = "TO_CROSS_CORNER"
            elif self.pickup_commanded and self._loading_branch_count() == 0:
                stage = "TO_REENTRY_CORNER"
        if self.stage == "LOADING_FORWARD" and self.delivery_side is not None:
            self.free[self.delivery_side].remove(self.destination)
            self.delivered = True
            self.output("Dropoff sequence complete at " + self.destination)
        common.RouteController._stage(self, stage, now)
        self.side_run_active = False
        self.last_side_end = now  # Each stage starts quiet: nothing counts as a recent side line.
        self.quiet_before_run = 0
        if stage == "TO_OUTER_CORNER":
            self.box_exit_seen = not (self.upper and EXIT_BOX_EDGE_BEFORE_CORNER)
            self.box_exit_gate = _PairCrossingGate()
        if stage == "TO_FINISH":
            self.marker_samples = 0
            self.marker_seen_at = None
        if self.upper and stage == "TO_BOX_EDGE" and BOX_EDGE_COUNTS_IN_PROGRESS and not self.box_edge_after_count:
            self.crossing.armed = True  # Side sensors on now = the box edge.

    def _leg_timed_out(self, pattern, now):
        if self.baseline_left_search_ms is None:
            return common.RouteController._leg_timed_out(self, pattern, now)
        # A blind interval has its own 30 s limit. Keep the normal limit for on-line travel.
        elapsed = self.clock.diff_ms(now, self.stage_started) - self.baseline_left_search_ms
        return (pattern[0] or pattern[1]) and elapsed >= self.profile["leg_timeout_ms"]

    def _search_b_baseline(self, now):
        if self.lost_since is None:
            self.lost_since = now
            self.output("B baseline after left turn: fronts dark, forward with +10 points on right")
        if self.clock.diff_ms(now, self.lost_since) >= 30000:
            return self.stop("B baseline after left turn: front line missing for 30 s; stopped")
        self.steer = 0
        self.drive.write(core.FOLLOW_DUTY, min(1.0, core.RIGHT_FOLLOW_DUTY + 0.10))
        return None

    def _resume_forward(self, pattern, now):
        if self.baseline_left_search_ms is not None and not (pattern[0] or pattern[1]):
            return self._search_b_baseline(now)
        if self.b_upper_exit_departure and not (pattern[0] or pattern[1]):
            if self.lost_since is None:
                self.lost_since = now
                self.output("B upper loaded exit: searching forward with +5 points on left")
                # Discard partial side markers from before the gap.
                self.branch.high_samples = self.branch.clear_samples = 0
                self.crossing.left_at = self.crossing.right_at = None
            if self.clock.diff_ms(now, self.lost_since) > 30000:
                return self.stop("B upper loaded exit: line lost for over 30 s; stopped")
            self.steer = 0
            self.drive.write(min(1.0, core.FOLLOW_DUTY + 0.05), core.RIGHT_FOLLOW_DUTY)
            return None
        return common.RouteController._resume_forward(self, pattern, now)

    def _follow(self, pattern, now):
        if self.baseline_left_search_ms is not None and not (pattern[0] or pattern[1]):
            return self._search_b_baseline(now)
        stage = self.stage
        if self.green_ramp_departure and (stage in RAMP_CLIMB_STAGES or stage == "COUNT_FIRST"):
            if not (pattern[0] or pattern[1]):
                if self.green_loss_started is None:
                    self.green_loss_started = now
                    self.output("Green departure: fronts dark, forward with +%d points on right"
                                % round(100 * GREEN_LOST_RIGHT_BOOST))
                if self.clock.diff_ms(now, self.green_loss_started) >= core.LINE_LOST_LIMIT_MS:
                    return self.stop("Green departure: front line not recovered; stopped")
                self.steer = 0
                self.drive.write(core.FOLLOW_DUTY, min(1.0, core.RIGHT_FOLLOW_DUTY + GREEN_LOST_RIGHT_BOOST))
                return None
            if self.green_loss_started is not None:
                self.output("Green departure: front line recovered, resuming line following")
                self.green_loss_started = None

        main_duty = (stage in MAIN_LINE_STAGES and POLARITY_MAIN_DUTY
                     and not (self.upper and stage in RAMP_CLIMB_STAGES + ("COUNT_FIRST",)))
        # Bay-entry trim is already applied in _follow_steered.
        bias = (A_LOWER_BAY_RIGHT_BIAS if self.profile["name"] == "B upper" and stage != "SPUR_IN"
                and (pattern[0] or pattern[1]) else 0)
        if not (main_duty or bias):
            return self._follow_inner(pattern, now)
        drive, duty = self.drive, core.MAIN_FOLLOW_DUTY
        self.drive = (_KeepDifferenceDrive(drive, bias) if MAIN_STEER_KEEPS_DIFFERENCE or bias
                      else _BiasDrive(drive, 0))
        if main_duty:
            core.MAIN_FOLLOW_DUTY = POLARITY_MAIN_DUTY
        try:
            return self._follow_inner(pattern, now)
        finally:
            self.drive, core.MAIN_FOLLOW_DUTY = drive, duty

    def _follow_inner(self, pattern, now):
        stage = self.stage
        if (stage == "TO_HOME_CORNER" and HOME_LEG_RECOVERY_MS and not (pattern[0] or pattern[1])
                and self.last_front_side
                and self.clock.diff_ms(now, self.stage_started) < HOME_LEG_RECOVERY_MS):
            if self.lost_since is None:
                self.lost_since = now
            self.output("Home leg: line lost, recovering towards the %s" % self.last_front_side.lower()) \
                if self.lost_since == now else None
            self._recover_line()
            return None
        if self.upper and stage in DESCENT_STAGES and not (pattern[0] or pattern[1]):
            self.last_front_side = None  # No recovery pivot: drive on to the baseline.
        if self.upper and stage in UPPER_DESCENT_STEER_STAGES and UPPER_DESCENT_STEER:
            drive, steer = self.drive, core.ONE_SIDE_STEER
            self.drive = _BiasDrive(drive, 0)  # Caps each wheel at 1.0.
            core.ONE_SIDE_STEER = UPPER_DESCENT_STEER
            try:
                return self._follow_steered(pattern, now)
            finally:
                self.drive, core.ONE_SIDE_STEER = drive, steer
        return self._follow_steered(pattern, now)

    def _follow_steered(self, pattern, now):
        stage = self.stage
        if self.upper and stage in RAMP_CLIMB_STAGES and RAMP_CLIMB_DUTY:
            drive, duty = self.drive, self.profile["ramp_duty"]
            # At full power the outer wheel cannot go above 1.0, so clipping it halved the
            # steering (30 Nov: veered off the line right after leaving home). Keep the
            # left/right difference by slowing the inner wheel instead, as on the main line.
            self.drive = (_KeepDifferenceDrive(drive) if MAIN_STEER_KEEPS_DIFFERENCE
                          else _BiasDrive(drive, 0))
            self.profile["ramp_duty"] = RAMP_CLIMB_DUTY
            try:
                return common.RouteController._follow(self, pattern, now)
            finally:
                self.drive, self.profile["ramp_duty"] = drive, duty
        bias = BAY_ENTRY_BIAS.get(self.profile["name"], 0) if stage == "SPUR_IN" else 0
        if bias:
            # Per-rack steer into the bays (see BAY_ENTRY_BIAS).
            drive = self.drive
            self.drive = _BiasDrive(drive, bias)
            try:
                return common.RouteController._follow(self, pattern, now)
            finally:
                self.drive = drive
        if stage not in ("TO_CROSS_CORNER", "TO_REENTRY_CORNER"):
            return common.RouteController._follow(self, pattern, now)
        # Treat it exactly like the existing home-corner approach (no recovery arc).
        self.stage = "TO_HOME_CORNER"
        try:
            return common.RouteController._follow(self, pattern, now)
        finally:
            self.stage = stage

    side_run_active = False
    last_side_end = 0
    quiet_before_run = 0

    def _track_side_quiet(self, pattern, now):
        """Remember how long the side sensors were quiet before the current side run."""
        if pattern[2] or pattern[3]:
            if not self.side_run_active:
                self.side_run_active = True
                self.quiet_before_run = self.clock.diff_ms(now, self.last_side_end)
        elif self.side_run_active:
            self.side_run_active = False
            self.last_side_end = now

    def _corner_too_soon(self):
        return self.side_run_active and self.quiet_before_run < CORNER_SIDE_QUIET_MS

    marker_samples = 0
    marker_seen_at = None

    def _finish_step(self, pattern):
        """TO_FINISH: marker-then-crossing counts as home too; never cross the field for it."""
        now = self.clock.now_ms()
        if self.clock.diff_ms(now, self.stage_started) >= FINISH_LEG_MAX_MS:
            return self.stop("Home marker not found within %d ms; stopped" % FINISH_LEG_MAX_MS)
        marker = (1, 1, 1, 0) if self.rack == "A" else (1, 1, 0, 1)
        if tuple(pattern) == marker:
            self.marker_samples += 1
            if self.marker_samples >= core.MARKER_CONFIRMATIONS:
                self.marker_seen_at = now
        else:
            self.marker_samples = 0
        was_seen = self.finish_seen
        result = common.RouteController._step(self, pattern)
        if (result is None and self.finish_seen and not was_seen and self.marker_seen_at is not None
                and self.clock.diff_ms(now, self.marker_seen_at) <= FINISH_MARKER_WINDOW_MS):
            self.route_complete = True
            return self.stop("Start area marker detected; %s route test complete; stopped"
                             % self.profile["name"])
        return result

    def _step(self, pattern):
        if (self.terminal is None and len(pattern) == 4
                and all(type(v) is int and v in (0, 1) for v in pattern)):
            now = self.clock.now_ms()
            self._track_side_quiet(pattern, now)
            if self.baseline_left_search_ms is not None and self.lost_since is not None and (pattern[0] or pattern[1]):
                self.baseline_left_search_ms += self.clock.diff_ms(now, self.lost_since)
                self.lost_since = None
            if self.b_upper_exit_departure and self.action is None:
                if self.branch.count:
                    self.b_upper_exit_departure = False  # First return row confirmed.
                elif not (pattern[0] or pattern[1]):
                    return self._resume_forward(pattern, now)
                else:
                    self.lost_since = None
        if (self.stage == "TO_FINISH" and not self.finish_seen and self.action is None
                and self.terminal is None and len(pattern) == 4
                and all(type(v) is int and v in (0, 1) for v in pattern)):
            return self._finish_step(pattern)
        if (self.stage == "TO_OUTER_CORNER" and self.action is None
                and self.terminal is None and len(pattern) == 4
                and all(type(v) is int and v in (0, 1) for v in pattern)
                and (self._corner_too_soon() or (OUTER_CORNER_IGNORE_MS and self.clock.diff_ms(
                    self.clock.now_ms(), self.stage_started) < OUTER_CORNER_IGNORE_MS))):
            now = self.clock.now_ms()
            self.previous_now = now
            self.corner_samples = 0  # Side sensors do not count towards the corner yet.
            if not getattr(self, "box_exit_seen", True) and self.box_exit_gate.observe(pattern):
                # The start box edge is met inside this window: it must still be seen.
                self.box_exit_seen = True
                self.output("Start box edge crossed: now looking for the corner")
            return self._follow(pattern, now)
        if (self.stage == "TO_OUTER_CORNER" and not getattr(self, "box_exit_seen", True)
                and self.action is None and self.terminal is None and len(pattern) == 4
                and all(type(v) is int and v in (0, 1) for v in pattern)):
            # Still inside the start box: follow until the box edge has been crossed.
            now = self.clock.now_ms()
            self.previous_now = now
            if self._leg_timed_out(pattern, now):
                return self.stop("TO_OUTER_CORNER stage timed out; stopped")
            if self.box_exit_gate.observe(pattern):
                self.box_exit_seen = True
                self.corner_samples = 0
                self.output("Start box edge crossed: now looking for the corner")
            return self._follow(pattern, now)
        if (self.stage not in ("TO_CROSS_CORNER", "TO_REENTRY_CORNER") or self.action is not None
                or self.terminal is not None or len(pattern) != 4
                or any(type(v) is not int or v not in (0, 1) for v in pattern)):
            return common.RouteController._step(self, pattern)
        # Both detours start at the observed bottom corner of the current aisle.
        now = self.clock.now_ms()
        if self.clock.diff_ms(now, self.stage_started) >= self.profile["leg_timeout_ms"]:
            return self.stop(self.stage + " stage timed out; stopped")
        fl, fr, left, right = pattern
        side = self.home_corner
        seen = left and not right if side == "LEFT" else right and not left
        self.corner_samples = (self.corner_samples + 1
                               if not (fl or fr) and seen and not self._corner_too_soon() else 0)
        if self.corner_samples >= core.SIDE_CONFIRMATIONS:
            if self.stage == "TO_REENTRY_CORNER":
                # The target was passed during aisle re-entry. Turn away from
                # the bottom-line leg and reacquire the same aisle heading north.
                turn = common.opposite(side)
                self.output("Corner: turning %s around to enter %s from the start end" %
                            (turn, self.destination))
                self._begin(core._Pivot(turn, now, timeout_ms=core.TURN_180_TIMEOUT_MS),
                            "COUNT_OUTER_LOADING")
            else:
                self.output("Corner: pivoting %s along the bottom line to the other aisle" % side)
                self._set_side(self.delivery_side)
                self._begin(self._pivot(side, now), "TO_OUTER_CORNER")
            return None
        return self._follow(pattern, now)


def _a_lower_class():
    """A lower through the shared RouteController, using the A-lower settings."""

    class ALowerRoute(common.RouteController):
        def __init__(self, drive, clock, gripper, output=print, test_pickup_bay=None, detector=None):
            profile = {"name": "A lower", "rack": "A", "level": "L", "destination": "Loading 1",
                       "leg_timeout_ms": a_lower_test.LEG_TIMEOUT_MS, "ramp_duty": 0.60}
            common.RouteController.__init__(self, profile, drive, clock, gripper, output,
                                            test_pickup_bay, detector)
    return ALowerRoute


ROUTE_BASES = (_a_lower_class(), a_upper_test.CompetitionController,
               b_lower_test.CompetitionController, b_upper_test.CompetitionController)


class TrafficLight:
    """Green while the TSOP4838 has produced an IR edge within IR_GREEN_HOLD_MS."""

    def __init__(self, pin, clock, hold_ms=IR_GREEN_HOLD_MS):
        self.clock = clock
        self.hold_ms = hold_ms
        self.last_edge = None
        pin.irq(trigger=pin.IRQ_FALLING, handler=self._on_edge)

    def _on_edge(self, pin):
        self.last_edge = self.clock.now_ms()

    def is_green(self):
        edge = self.last_edge
        return edge is not None and self.clock.diff_ms(self.clock.now_ms(), edge) < self.hold_ms


class Indicators:
    """Amber flashes; red shows a carried north box, green a carried south box."""

    def __init__(self, red, green, amber, clock):
        self.red, self.green, self.amber, self.clock = red, green, amber, clock

    def update(self, carrying):
        self.amber.value(1 if (self.clock.now_ms() // AMBER_FLASH_MS) % 2 == 0 else 0)
        self.red.value(1 if carrying == "N" else 0)
        self.green.value(1 if carrying == "S" else 0)

    def off(self):
        for led in (self.red, self.green, self.amber):
            led.value(0)


def board_indicators():
    from machine import Pin
    return Indicators(Pin(RED_LED_GPIO, Pin.OUT, value=0), Pin(GREEN_LED_GPIO, Pin.OUT, value=0),
                      Pin(AMBER_LED_GPIO, Pin.OUT, value=0), core.SystemClock())


def tilt_to(gripper, angle):
    """Set the tilt servo angle if this gripper has one (0 = up, 15 = down)."""
    command = getattr(gripper, "_tilt", None)
    if command is not None:
        command(angle)


def ir_gated(route_class):
    """A route whose start waits with the wheels stopped: for the green light if
    USE_IR_TRAFFIC_LIGHT, otherwise a fixed RAMP_WAIT_MS."""

    class IrGatedRoute(route_class):
        def __init__(self, *args, light=None, **kwargs):
            route_class.__init__(self, *args, **kwargs)
            if light is None and USE_IR_TRAFFIC_LIGHT:
                light = board_traffic_light()
            self.light = light
            self.ir_waiting = False
            self.wait_started = None
            self.leds = None

        def carrying(self):
            if not self.pickup_commanded or self.delivered:
                return None
            return self.polarity
            self.ir_pattern = None

        def start(self, pattern):
            self.drive.stop()
            self.ir_waiting = True
            self.wait_started = self.clock.now_ms()
            if USE_IR_TRAFFIC_LIGHT:
                tilt_to(self.gripper, IR_TILT_DEG)
                self.output("Waiting for the green light (IR tilt %d deg)" % IR_TILT_DEG)
            else:
                self.output("Waiting %d ms before the ramp" % RAMP_WAIT_MS)
            return None

        def step(self, pattern):
            result = self._gated_step(pattern)
            if self.leds is not None:
                if result is None:
                    self.leds.update(self.carrying())  # Amber flashes while running.
                else:
                    self.leds.off()
            return result

        def _gated_step(self, pattern):
            if not self.ir_waiting:
                return route_class.step(self, pattern)
            if self.terminal is not None:
                return self.terminal
            self.drive.stop()
            if USE_IR_TRAFFIC_LIGHT:
                if not self.light.is_green():
                    return None
                core._tilt(self.gripper, "tilt_down")
                self.output("Green light: going up the ramp")
            else:
                if self.clock.diff_ms(self.clock.now_ms(), self.wait_started) < RAMP_WAIT_MS:
                    return None
                self.output("Ramp wait over: going up the ramp")
            self.ir_waiting = False
            return route_class.start(self, pattern)

    return IrGatedRoute


def board_traffic_light():
    from machine import Pin
    return TrafficLight(Pin(IR_GPIO, Pin.IN), core.SystemClock())


def board_hall_sensor():
    from machine import ADC, Pin
    return HallSensor(ADC(Pin(HALL_GPIO)))


def polarity_route(base):
    class PolarityRoute(PolarityMixin, base):
        def __init__(self, drive, clock, gripper, output=print, hall=None, free=None):
            self._polarity_init(hall, free)
            base.__init__(self, drive, clock, gripper, output,
                          test_pickup_bay=None, detector=self._detect)
            if self.upper:
                if not 0 < POLARITY_RAMP_DUTY <= (1 if MAX_SPEED_MODE else 1 - core.ONE_SIDE_STEER):
                    raise ValueError("Ramp duty must leave room for steering corrections")
                self.profile["ramp_duty"] = POLARITY_RAMP_DUTY

        def _loaded_turn_contacts(self):
            if self.upper or self.profile["name"] != "A lower":
                return base._loaded_turn_contacts(self)
            return LOWER_PICKUP_TURN_CONTACTS.get(self.bay, LOWER_PICKUP_TURN_DEFAULT)
    return PolarityRoute


class _OpeningALower(polarity_route(ROUTE_BASES[0])):
    """Join B lower from the A-side baseline or directly from a south dropoff."""

    def _dropoff_departure(self):
        if self.delivery_side == "B":
            return "RIGHT", "B_AISLE_HANDOFF"
        return common.RouteController._dropoff_departure(self)

    left_markers = 0
    waiting_for_high = False  # Clear the line under the sensor after the A-side pivot.
    stable_samples = 0

    def _finish_step(self, pattern):
        if self.home_corner != "LEFT":
            return PolarityMixin._finish_step(self, pattern)
        now = self.clock.now_ms()
        if self.clock.diff_ms(now, self.stage_started) >= self.profile["leg_timeout_ms"]:
            return self.stop("A lower to B lower: fourth left marker not found; stopped")

        left_high = bool(pattern[2])
        self.stable_samples = self.stable_samples + 1 if left_high == self.waiting_for_high else 0
        if self.stable_samples >= core.SIDE_CONFIRMATIONS:
            self.stable_samples = 0
            self.waiting_for_high = not left_high
            if left_high:
                self.left_markers += 1
                self.output("A lower to B lower: left marker %d/4" % self.left_markers)
            elif self.left_markers == 3:
                # The third stripe is clear. Approach and turn exactly as at the A
                # aisle entrance, reflected left. Time the departure guard from
                # the turn onto the baseline, not from the last stripe.
                self.departure_started = self.stage_started
                self.outer_inward = "LEFT"
                self._stage("TO_FIRST_CORNER", now)
                self.output("Three box markers cleared: seek B aisle left corner (0010)")
        return self._follow(pattern, now)


class PolarityMission(mission_module.CompetitionMission):
    """The existing four-round mission with polarity-based pickup and delivery."""

    def __init__(self, drive, clock, gripper, output=print, hall=None, light=None, leds=None):
        mission_module.CompetitionMission.__init__(
            self, _RecordingDrive(drive), clock, gripper, output,
            route_factories=tuple(_OpeningALower if i == 0 else polarity_route(ROUTE_BASES[i])
                                  for i in ROUND_ROUTES))
        if hall is None:
            hall = board_hall_sensor()
        self.hall = hall
        if light is None and USE_IR_TRAFFIC_LIGHT:
            light = board_traffic_light()
        self.light = light
        self.wait_started = None
        self.leds = board_indicators() if leds is None else leds
        self.pending_round = None
        gripper.open_deg = POLARITY_GRIPPER_OPEN_DEG
        gripper.closed_deg = POLARITY_GRIPPER_CLOSED_DEG
        core.TILT_CARRY_DEG = POLARITY_TILT_CARRY_DEG
        core.TURN_180_TIMEOUT_MS = POLARITY_TURN_180_TIMEOUT_MS  # This mission's run only.
        self.free = {side: list(names) for side, names in SIDE_LOADINGS.items()}
        self.profile = {"name": "Polarity competition: 4 racks, N left / S right"}

    @property
    def reverse_drive(self):
        # Include home reset commands, which bypass the rack controller.
        return self.drive

    def _begin_round(self, pattern, from_ramp=False, b_branches_passed=None):
        if (self.round_index in UPPER_ROUND_INDEXES and self.pending_round is None
                and not (USE_IR_TRAFFIC_LIGHT and self.light.is_green())):
            # Facing the ramp and the traffic light: hold before going up.
            self.drive.stop()
            tilt_to(self.gripper, IR_TILT_DEG)
            self.pending_round = (pattern, from_ramp)
            self.state = "WAIT_GREEN"
            self.wait_started = self.clock.now_ms()
            self.output("ROUND %d/4: %s before the ramp" % (
                self.round_index + 1, "waiting for the green light" if USE_IR_TRAFFIC_LIGHT
                else "waiting %d ms" % RAMP_WAIT_MS))
            flush_trace()  # Stationary: write the log so far.
            return None
        wait = self.pending_round
        self.pending_round = None
        self.current = self.factories[self.round_index](
            self.drive, self.clock, self.gripper, self.output, hall=self.hall, free=self.free)
        self.state = "RUN_ROUND"
        self.output("ROUND %d/4 starting | %s | free: %s" % (
            self.round_index + 1, POLARITY_REVISION, self.free))
        self.current.green_ramp_departure = self.current.upper and USE_IR_TRAFFIC_LIGHT
        if b_branches_passed is not None:
            self.current.first_bay_branches -= b_branches_passed
            self.current._stage("COUNT_FIRST", self.clock.now_ms())
            # The exit pivot already set forward drive. The fresh counter starts disarmed.
            result = None
        elif from_ramp:
            # A stationary wait preserves the heading seen at the home pivot.
            heading_at_wait = bool(self.current.green_ramp_departure and wait and any(wait[0][:2]))
            result = self.current.start_from_ramp(pattern, heading_confirmed=heading_at_wait)
        else:
            result = self.current.start(pattern)
        return None if result is None else self.stop("Round start failed: " + str(result))

    def start(self, pattern):
        self.gripper.open()  # Re-open at this mission's wider angle.
        baseline = self.hall.calibrate()
        self.output("Hall baseline %.3f V (keep boxes away from the sensor at start)" % baseline)
        return mission_module.CompetitionMission.start(self, pattern)

    def carrying(self):
        """Polarity of the box held now, or None."""
        c = self.current
        if c is None or not c.pickup_commanded or c.delivered:
            return None
        return c.polarity

    def step(self, pattern):
        result = mission_module.CompetitionMission.step(self, pattern)
        if self.terminal is None:
            self.leds.update(self.carrying())
        return result

    def stop(self, message="Competition stopped"):
        try:
            return mission_module.CompetitionMission.stop(self, message)
        finally:
            self.leds.off()

    def _step(self, pattern):
        if (self.state == "PREPARE_NEXT" and self.terminal is None and HOME_RESET_ONE_SIDE_STOPS
                and len(pattern) == 4):
            # The home reset already confirmed the pose (a side sensor on the home line, not
            # necessarily 1111): wait for the gripper, then start the round from 1111.
            self.drive.stop()
            if self.clock.diff_ms(self.clock.now_ms(), self.prepared_at) >= mission_module.GRIPPER_WAIT_MS:
                self.round_index += 1
                return self._begin_round((1, 1, 1, 1))
            return None
        if self.state != "WAIT_GREEN" or self.terminal is not None:
            result = mission_module.CompetitionMission._step(self, pattern)
            if result is not None or self.state != "RUN_ROUND" or self.round_index != 0:
                return result
            a = self.current
            if a.stage == "B_AISLE_HANDOFF" and a.delivered:
                passed = common.field_map.first_branch(a.outer_aisle, a.destination)
                self.output("A lower complete: right turn out of %s confirmed, entering B lower" % a.destination)
            elif a.stage == "COUNT_FIRST" and a.left_markers == 3:
                passed = 0
                self.output("A lower complete: fourth left corner confirmed, entering B lower")
            else:
                return None
            a.route_complete = True
            self.completed_rounds += 1
            self.round_index += 1
            return self._begin_round(pattern, b_branches_passed=passed)
        self.drive.stop()
        if USE_IR_TRAFFIC_LIGHT:
            if not self.light.is_green():
                return None
            self.output("Green light: going up the ramp")
        else:
            if self.clock.diff_ms(self.clock.now_ms(), self.wait_started) < RAMP_WAIT_MS:
                return None
            self.output("Ramp wait over: going up the ramp")
        core._tilt(self.gripper, "tilt_down")
        pattern_at_wait, from_ramp = self.pending_round
        self.pending_round = (pattern_at_wait, from_ramp, "released")
        return self._begin_round(tuple(pattern), from_ramp)

    def _finish_mission(self):
        remaining = [name for side in SIDE_LOADINGS for name in self.free[side]]
        if remaining:
            return self.stop("Delivery incomplete. No completed dropoff at: %s; stopped" %
                             ", ".join(remaining))
        self.route_complete = True
        return self.stop("All four loading areas received a completed dropoff sequence; stopped")

    def _make_home_reset(self, now):
        flush_trace()  # The round has just ended and the robot is stopped.
        # The save takes about 0.7 s. The reset's timed moves (axle drive, stop) start from
        # `now`, so taking `now` before the save used them all up and the pivot began with no
        # forward drive (30 Nov). Start the timers after the save.
        now = self.clock.now_ms()
        side = "LEFT" if self.current.rack == "A" else "RIGHT"
        # Before an upper round, stop facing the ramp; otherwise reverse onto the home line.
        reset_class = _HomeResetOneSide if HOME_RESET_ONE_SIDE_STOPS else mission_module._HomeReset
        return reset_class(side, now, reverse_to_start=self.round_index + 1 not in FROM_RAMP_ROUNDS)

    def _after_home_reset(self, pattern, now):
        if self.round_index + 1 not in FROM_RAMP_ROUNDS:
            return mission_module.CompetitionMission._after_home_reset(self, pattern, now)
        self.reset = None
        self.round_index += 1
        return self._begin_round(pattern, from_ramp=True)


# Reversing onto the home position, one side sensor on the home line is enough to stop (30 Nov:
# waiting for all four sensors (1111) let the robot back past the position when it came in
# crooked). Three consecutive samples, as for 1111.
HOME_RESET_ONE_SIDE_STOPS = True
# The home pivot is treated like the other pivots: it keeps turning this long once the front
# pair has found the line, so the robot is centred on it before it reverses straight onto the
# home position (30 Nov: it stopped on the line's edge, crooked, and was not centred).
HOME_RESET_EXTRA_TURN_MS = 0  # Was 150: with the axle drive working, it swung past the line (30 Nov).
# Drive this much further forward than the standard axle drive (8 cm / 20 cm/s = 400 ms) after the
# side sensor first finds the home line, before the pivot, so the axle (the pivot centre) is on
# the centre line and the robot faces the ramp straight (30 Nov: it was not centred, then left
# the home area crooked and turned too early).
HOME_RESET_AXLE_EXTRA_MS = 0  # Was 150 (30 Nov); the drive was being skipped, not too short.
HOME_RAMP_ADVANCE_MS = 500  # Forward travel inside the start box before facing the ramp.
# After a side sensor finds the home line while reversing, drive forward until a front
# sensor is on it (this many samples in a row), at most this long, so the robot sits on the
# line instead of just behind it (30 Nov: it stopped with only SL on the line and the fronts
# about 330 ms of travel short of it). Both fronts never lit together, so one is enough.
HOME_RESET_FORWARD_MAX_MS = 300  # Was 500: it ran on past the line to all four sensors dark.
HOME_RESET_FRONT_SAMPLES = 2


class _HomeResetOneSide(mission_module._HomeReset):
    """Home reset: centred pivot, then a straight reverse that stops on one side sensor."""

    def __init__(self, side, now, reverse_to_start=True):
        mission_module._HomeReset.__init__(self, side, now, reverse_to_start)
        axle_ms = (core.HOME_RESET_AXLE_MS + HOME_RESET_AXLE_EXTRA_MS
                   if reverse_to_start else HOME_RAMP_ADVANCE_MS)
        self.pivot = core._PivotPlus(core._Pivot(side, now, axle_ms=axle_ms), HOME_RESET_EXTRA_TURN_MS)
        self.pivot.side = side
        self.forward_started = None
        self.front_samples = 0

    def step(self, drive, clock, now, pattern, output):
        if self.forward_started is not None:
            # Forward until the fronts are on the line, so the robot ends square on it.
            self.front_samples = self.front_samples + 1 if pattern[0] or pattern[1] else 0
            if (self.front_samples >= HOME_RESET_FRONT_SAMPLES
                    or clock.diff_ms(now, self.forward_started) >= HOME_RESET_FORWARD_MAX_MS):
                drive.stop()
                return "DONE"
            drive.write(core.FOLLOW_DUTY, core.RIGHT_FOLLOW_DUTY)
            return None
        if self.started is not None and (pattern[2] or pattern[3]):
            pattern = (1, 1, 1, 1)  # Counts like the home line under all four.
        result = mission_module._HomeReset.step(self, drive, clock, now, pattern, output)
        if result == "DONE" and self.reverse_to_start and HOME_RESET_FORWARD_MAX_MS > 0:
            self.forward_started = now
            self.label = "HOME RESET FORWARD TO LINE"
            output("Home line found: forward until a front sensor is on it")
            return None
        return result


def board_main():
    """Console start (as the other Competition entries)."""
    common.board_main(PolarityMission, "Polarity competition: 4 racks, N left / S right")


class _Ring:
    """Fixed-size buffer, allocated once: the oldest entry is overwritten when it is full.
    A growing list needs a new, larger, contiguous block each time it doubles, and on the
    board that failed after a few minutes (30 Nov: "memory allocation failed, allocating 4096
    bytes" at the 513th sample, which killed the run and lost the log)."""

    def __init__(self, size):
        self.buf = [None] * size
        self.size = size
        self.start = 0
        self.count = 0

    def append(self, item):
        if self.count < self.size:
            self.buf[(self.start + self.count) % self.size] = item
            self.count += 1
        else:
            self.buf[self.start] = item
            self.start = (self.start + 1) % self.size

    def clear(self):
        for index in range(self.size):
            self.buf[index] = None
        self.start = 0
        self.count = 0

    def __len__(self):
        return self.count

    def __getitem__(self, index):
        if index < 0:
            index += self.count
        if not 0 <= index < self.count:
            raise IndexError("ring index out of range")
        return self.buf[(self.start + index) % self.size]


def _merge_trace_lines(events, samples):
    """Yield events [(ms, text)] and samples [(ms, text)] in time order, events first on ties.
    A generator: the whole merged log is never held in memory at once."""
    i = j = 0
    while i < len(events) or j < len(samples):
        if j >= len(samples) or (i < len(events) and events[i][0] <= samples[j][0]):
            yield "%d ms | # %s" % events[i]
            i += 1
        else:
            yield samples[j][1]
            j += 1


def _merge_trace(events, samples):
    return list(_merge_trace_lines(events, samples))


def _keep_previous_trace():
    """Shift last -> prev -> prev2 -> prev3 (the oldest is dropped) if the last trace is long."""
    try:
        import os
        if os.stat(ROUTE_TRACE_FILE)[6] < ROUTE_TRACE_KEEP_MIN_BYTES:
            return
        names = (ROUTE_TRACE_FILE,) + ROUTE_TRACE_HISTORY
        for index in range(len(names) - 1, 0, -1):
            try:
                os.remove(names[index])
            except OSError:
                pass
            try:
                os.rename(names[index - 1], names[index])
            except OSError:
                pass
    except OSError:
        pass


def _save_route_trace(messages):
    """Write the trace (a list or a generator). Never raises: a failed save must not stop a run."""
    try:
        import gc
        gc.collect()  # Contiguous memory for the file buffer after minutes of running.
    except ImportError:
        pass
    try:
        with open(ROUTE_TRACE_FILE, "w") as stream:
            stream.write(POLARITY_REVISION + "\n")
            for message in messages:
                stream.write(message + "\n")
    except Exception as error:  # OSError, or MemoryError on the board.
        print("Route trace unavailable: " + repr(error))
        try:
            with open(ROUTE_TRACE_FILE, "a") as stream:
                stream.write("Route trace incomplete: " + repr(error) + "\n")
        except Exception:
            pass


def button_main():
    run_button_mission(PolarityMission, "First competition")


def run_button_mission(factory, name):
    """Button start/stop: press and release GP22 to start; press again to stop."""
    from machine import Pin, PWM
    core.GRIPPER_OPEN_DEG = POLARITY_GRIPPER_OPEN_DEG
    core.GRIPPER_CLOSED_DEG = POLARITY_GRIPPER_CLOSED_DEG
    if MAX_SPEED_MODE:
        apply_max_speed()
    core.TILT_CARRY_DEG = POLARITY_TILT_CARRY_DEG
    button = Pin(BUTTON_GPIO, Pin.IN, Pin.PULL_UP)

    class ButtonStop(Exception):
        pass

    class StopClock(core.SystemClock):
        def sleep_ms(self, duration):
            if not button.value():
                raise ButtonStop()
            core.time.sleep_ms(duration)

    def wait_button_level(level):
        clock = core.SystemClock()
        held_since = None
        while True:
            now = clock.now_ms()
            if button.value() == level:
                if held_since is None:
                    held_since = now
                elif clock.diff_ms(now, held_since) >= BUTTON_DEBOUNCE_MS:
                    return
            else:
                held_since = None
            clock.sleep_ms(core.POLL_MS)

    events = _Ring(ROUTE_TRACE_MAX_EVENTS)
    samples = _Ring(ROUTE_TRACE_MAX_SAMPLES)
    hall_by_bay = {}
    counts = [0, 0]  # Events and samples seen (kept or not).
    last_sample = [None, 0]  # Text after the timestamp, and when it was kept.
    trace_clock = core.SystemClock()

    def record(message):
        try:
            record_message(message)
        except Exception:
            pass  # Logging must never stop a run (a MemoryError here killed one on 30 Nov).

    def record_message(message):
        if message.startswith("Hall bay "):
            hall_by_bay[message.split(" | ", 1)[0]] = message
            return
        if " ms | FL/FR/SL/SR=" in message[:30]:
            counts[1] += 1
            stamp, rest = message.split(" ms | ", 1)
            stamp = int(stamp)
            if rest == last_sample[0] and stamp - last_sample[1] < ROUTE_TRACE_KEEPALIVE_MS:
                return  # Nothing changed since the kept sample.
            last_sample[0], last_sample[1] = rest, stamp
            samples.append((stamp, message))
            if LIVE_TRACE_PRINT:
                print(message)
            return
        counts[0] += 1
        events.append((trace_clock.now_ms(), message))
        if LIVE_TRACE_PRINT:
            print("%d ms | # %s" % events[-1])

    def flush():
        _save_route_trace(trace_lines())

    def trace_lines():
        for hall_line in list(hall_by_bay.values()):
            yield hall_line
        for line in _merge_trace_lines(events, samples):
            yield line
        yield "Trace: %d of %d events and %d of %d samples kept" % (
            len(events), counts[0], len(samples), counts[1])

    global TRACE_FLUSH
    TRACE_FLUSH = flush
    pins = tuple(Pin(gpio, Pin.IN) for gpio in core.SENSOR_GPIOS)
    left_dir, left_pwm, unused = core.DRIVE_MOTORS[0]
    drive = core.build_drive(Pin, PWM, motor_config=(
        (left_dir, left_pwm, core.POWERED_LEFT_FORWARD_SIGN), core.DRIVE_MOTORS[1]))
    if MAX_SPEED_MODE:
        drive = _BiasDrive(drive, 0)  # Caps steering on top of full power at 1.0.
    try:
        gripper = core.ServoGripper(Pin, PWM, core.GRIPPER_OPEN_DEG, core.GRIPPER_CLOSED_DEG,
                                   tilt_gpio=core.TILT_GPIO)
        while True:
            print(name + ": face the ramp at 1111, then press and release GP22")
            wait_button_level(1)
            wait_button_level(0)
            wait_button_level(1)
            if tuple(pin.value() for pin in pins) != (1, 1, 1, 1):
                print("Not started: face the ramp with all four sensors HIGH")
                continue
            _keep_previous_trace()  # Once per run: shift the long previous logs along.
            events.clear()
            samples.clear()
            hall_by_bay.clear()
            counts[0] = counts[1] = 0
            last_sample[0], last_sample[1] = None, 0
            try:
                clock = StopClock()
                if not button.value():
                    raise ButtonStop()
                core.open_gripper_before_route(gripper, drive, clock, output=record)
                result = common.run_route(factory, pins, drive, clock, gripper,
                                          output=record, trace_interval_ms=ROUTE_TRACE_INTERVAL_MS)
                record(result)
            except ButtonStop:
                result = "Stopped by button"
                record(result)
            except BaseException as error:
                record("Run interrupted: " + str(error))
                raise
            finally:
                drive.stop()
                _save_route_trace(trace_lines())
            print(result)
    except KeyboardInterrupt:
        print("Stopped")
    finally:
        drive.stop()
        TRACE_FLUSH = None  # This run's buffers are gone: a later flush must not write them.


if __name__ == "__main__":
    import sys
    _package = globals().get("__package__")
    _shared = (_package + "." if _package else "") + "first_competition"
    sys.modules.setdefault(_shared, mission_module)
    button_main()
