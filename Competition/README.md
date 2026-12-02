# Competition route development

Local baseline: remote main `ed9ef20`, fetched on 23 November 2026. Four separate
route test entries and the combined `first_competition.py` entry are available.
The combined entry sorts by Hall polarity and resets at home between racks.
The user reported the AL full route working. AU, BL, BU and combined round
transitions still require physical acceptance of the current local revisions.
See `../docs/STATUS.md` for the separate Pico syntax/import checks. Publishing
the code does not establish physical acceptance.

## Files and upload selection

| File | Role |
| --- | --- |
| `a_lower_test.py` | **Run this file** for the new A1L through A6L test. Console `start` begins one run. |
| `a_lower_full_test.py` | **Self-contained full AL serial test.** Starts in the box at `1111`, includes the validated rack links, A6L pickup, Loading 1 and home; no on-board project dependencies. |
| `a_upper_full_test.py` | **Self-contained AU Hall test.** GP22 starts the A-upper round with polarity-based pickup and delivery. |
| `b_lower_full_test.py` | **Self-contained BL serial test.** B1L..B6L, Loading 3 and home. |
| `b_lower_area_test.py` | **Self-contained BL area-entry test.** Begin before B1L at `1100`; first stable LEFT enters B1L. Hall polarity selects pickup and loading. |
| `b_upper_full_test.py` | **Self-contained BU serial test.** B1U..B6U, ramp descent, Loading 4 and home. |
| `a_upper_test.py` | Run A1U through A6U, descend to the start baseline, then Loading 2 and home. |
| `b_lower_test.py` | Run B1L through B6L, then Loading 3 and home. |
| `b_upper_test.py` | Run B1U through B6U, descend to the start baseline, then Loading 4 and home. |
| `route_common.py` | Shared sequencer and board entry for the three additional tests and the combined entry. Imports the A-lower helpers without running that route. |
| `field_map.py` | Reusable symbolic topology: all 24 rack locations, four loading areas, three aisles, ramp, box edge and home. Also records the planned round order. No physical dimensions are required. |
| `first_competition.py` | **Full four-round GP22 entry** and the shared action library. Runs the Hall-sorting mission from the current route modules. |
| `polarity_competition.py` | Hall pickup and delivery planning, occupancy tracking and GP22 start/stop for the combined entry. |
| `loading_area_test.py` | **Self-contained AL rack-area test.** Begin at `1100` before A1L; the first stable RIGHT signal enters the rack route. |

For A lower, copy `a_lower_test.py`, `field_map.py` and
`first_competition.py` together to the Pico root. For any additional route,
also copy `route_common.py` and the chosen test entry. For the combined run,
copy the eight modular Python files to the Pico root. Keep their module names
and run `first_competition.py`, or use a Pico `main.py` wrapper that calls
`first_competition.board_main()` to wait for GP22 at power-on. The test entry
files contain their own route profiles and test settings.

For a standalone console test, place the vehicle facing the ramp with all four
sensors HIGH. Start the entry in the Pico interpreter, then type `start`. The claw opens and tilts down while
the wheels remain stopped for the original three seconds. GP22 remains an
active-low stop input; Ctrl+C also stops. A terminal run never restarts itself.
A new console `start` creates a new run after the vehicle is deliberately reset
to the starting pose **facing the ramp**. The previous route finishes facing
along the baseline, so reset the heading before starting another route.
The combined entry performs the reset automatically between rounds, using the
provisional settings below. Stopping the wheels retains the last servo command.

## Polarity competition (25 November)

`polarity_competition.py` is the four-rack mission with magnetic sorting. It adds
only a planning layer; every manoeuvre is the existing route code.

- DRV5055 Hall sensor on GP26 (ADC0, pin 31). The no-magnet level is measured at
  start with boxes clear of the sensor. All four racks use +/-40 mV relative to that
  baseline. A rise of 40 mV or more is north. A fall of 40 mV or more is south.
- Racks run in the usual order (A lower, A upper, B lower, B upper). At each bay end
  the robot drives 0.2 s further in (`HALL_APPROACH_MS`), reads the sensor, backs up the
  same 0.2 s, then picks up at the first magnet or moves on to the next bay.
- North prefers Loading 1/2 (left) and south prefers Loading 3/4 (right). If both
  preferred areas are occupied, use a free area on the other side. Choose the
  rack's usual area if available on the selected side, otherwise the first free area.
- At B2L the fronts must have seen the line together and accumulated 600 ms
  with either front on the line. Three consecutive readings with both fronts
  dark then start the Hall check.
- From any B lower pickup, turn right onto the main aisle for a same-side drop.
  Starting at the rack exit line, either side sensor seeing a line resets the
  timer. After both sides stay clear for 2 s, the next right-only branch with a
  front sensor on the line is Loading 4. The following right branch is Loading 3.
- At all four loading areas, reverse straight for 300 ms with the claw closed before
  lowering and opening the gripper.
- After release, reverse straight until either side sensor is high for three
  consecutive readings. If either side is already high when reversing starts,
  first wait for three consecutive readings with both sides clear. The four-second
  timeout runs from the start of reversing through both checks.
- A loading area is recorded after the gripper release and exit manoeuvre
  complete. The mission reports success after all four dropoffs and home returns.
  If four rounds finish with an unserved area, the console lists it. This entry
  runs one pickup per rack and the gripper has no independent release feedback.
- Upper racks turn towards the selected delivery side at the ramp base (existing outer-aisle
  path). A lower-rack box for the other side is carried to its aisle corner, pivots
  along the bottom line through home, and enters the other aisle with the existing
  outer-corner and loading stages.
- Between rounds the home reset turns from the side the round actually finished on.
  After A lower, follow the ramp heading for five seconds before accepting a row.
  Turn left into A1U at the first fresh confirmed left branch after the lock.
  A crossing held through the deadline must clear before another can count.
- The gripper opens to 180 degrees (`POLARITY_GRIPPER_OPEN_DEG`), as in the route tests.
- After release, both wheels reverse straight at 60%.
  Either side sensor can confirm the main line. Pivot in place and drive forward
  on front-line reacquisition. Loading 1/2 turn right, and Loading 3/4 turn left
  to face home on the mirrored aisle.
- The 180-degree turns get 12 s (`POLARITY_TURN_180_TIMEOUT_MS`) instead of 8 s; with a
  box the pickup turn timed out partway round on 25 November.
- Upper racks climb the ramp at 0.80 (`POLARITY_RAMP_DUTY`); 0.60 stalled at the foot.
- All in-place turns, including loaded 180-degree turns and line recovery,
  use 60% duty on each wheel in opposite directions. Startup, connector and
  loaded turns continue spinning through two consecutive both-front samples.
- Forward travel in the pickup area receives five extra duty percentage points.
  All double-wheel reverses command 61% on each wheel for every front sensor pattern.
  At A1L, the loaded turn finishes on the first confirmed front pair after both fronts clear the starting line.
  Loaded A-upper pickups reverse to either side marker. Stop to confirm it, advance 600 ms, then pivot left onto the descent line. The reverse timeout is four seconds. B upper uses a 1,000 ms loaded reverse and lower racks use 1,700 ms.
  For forward motion, final motor output adds one duty point equally on both sides to nonzero magnitudes, capped at 100%.
  Once spinning, the wheels keep the same commands while confirming front-pair contacts.
- B upper forward line following uses the same ten-point left-over-right trim as
  A lower bay entry, with sensor steering applied on top. On either upper rack,
  from IR release to the first bay, loss of both fronts commands straight-ahead
  search at 60% left and 70% right before motor trim. Either front seeing the
  line restores tracking; the existing five-second line-loss limit stops the search.
- After an upper-rack pickup, A turns left and B turns right. Time the turn from the
  first spin command after the advance and pause. At the first control tick after
  1650 ms have elapsed, switch directly to forward drive regardless of line readings.
- `button_main()` runs the mission from the GP22 button (pin 29 to GND pin 28): press and
  release to start from `1111`, press to stop. A new run requires a fresh press
  and release from the start pose. Idle, press and release each require 50 ms
  of steady input. A lower uses the same shared Hall route as the A-lower-only
  firmware tested on the vehicle.
- The GP22 run buffers its latest 96 trace messages in RAM. Wheel and sensor
  samples are recorded every 100 ms, at action changes and at completion.
  After stopping the wheels, the program saves the trace to `last_route.log`
  on the Pico. A power interruption during the run can leave the previous trace
  in that file.

Upload `polarity_competition.py` with the seven modular files (`first_competition.py`,
`a_lower_test.py`, `a_upper_test.py`, `b_lower_test.py`, `b_upper_test.py`,
`route_common.py`, `field_map.py`). Run `first_competition.py` to wait for GP22.
Desktop checks: `python -B -m unittest discover -s tests -p test_polarity_competition.py -v`.


### Traffic light before the ramp (26 November)

Before each upper round (A upper, B upper) the robot faces the ramp and the traffic
light. It stays stopped in `WAIT_GREEN` until the TSOP4838 IR receiver on GP14 (header
pin 19) sees the green light's IR, then starts the round up the ramp. Green means an IR
edge within the last `IR_GREEN_HOLD_MS` (1.2 s); the green light sends ~160 ms of IR
about once a second (bench, 24 November). If it is already green, the round starts at
once. There is no time limit; the GP22 button or Ctrl+C stops the wait.

26 November: the receiver saw no IR from the green light (connection to check), so
`USE_IR_TRAFFIC_LIGHT = False` for now: each upper round waits a fixed `RAMP_WAIT_MS`
(5 s) at the start position instead. Set it to True to wait for green again.

A lower only: while driving forward into each bay (`SPUR_IN`), the left wheel runs
`A_LOWER_BAY_RIGHT_BIAS` (0.10) faster than the right, split evenly, to steer slightly right.
Also on A lower only, the bay-to-bay advance after the bay-link pivot finds the line is
`A_LOWER_BAY_LINK_EXTRA_MS` (100 ms) longer.

Indicator LEDs (active high): amber GP28 flashes 0.5 s on / 0.5 s off for the whole run;
red GP17 is on while carrying a north box and green GP27 while carrying a south box, from
pickup until the dropoff sequence completes. All three switch off when the mission stops.

Further polarity-mission changes from the 26 November vehicle runs:
- Round order: A lower -> B lower -> A upper -> B upper (`ROUND_ROUTES`). A upper starts
  from the home pivot straight up the ramp (`FROM_RAMP_ROUND`); other rounds reverse
  into the box at `1111` first. Upper rounds wait `RAMP_WAIT_MS` (5 s) before the ramp.
- B lower mirrors A lower: bay entry biased left, bay-link advance +100 ms.
- Upper racks: bay end on the first
  dark reading, or front-right alone for 3 s (`UPPER_RIGHT_ONLY_END_MS`); after a pickup
  (A and mirrored B) and for an empty rack, reverse to the centre line, advance, and pivot
  skipping the adjacent line (`AU_EXIT_LINE = 2`) plus 150 ms. The empty-rack exit replaces
  the lower-rack 180 turn, which spun 360 on the upper crossroads.
- Upper descent: after the return turn, both sides must stay clear for 2 s to leave the rack.
  The first fresh crossing is the start-box edge. The second is the baseline. Each crossing
  requires the two side sensors to light within 300 ms of each other (`_PairCrossingGate`). At the baseline, drive forward for
  500 ms and pause for 150 ms before turning towards the selected loading aisle.
- Ramp climb at 1.0 (`RAMP_CLIMB_DUTY`) and main-aisle following at 1.0
  (`POLARITY_MAIN_DUTY`), wheels capped at 1.0; timed manoeuvres keep their tuned speeds.
- Open: on 26 November a north box at A5L read -0.146 V and was sent to the south side;
  the Hall sign may depend on which box face points at the sensor.

## Testing the three mirrored routes (25 November)

Open exactly one of the following files and use **MicroPico Run** through the
existing serial connection. No project dependency upload is required.

| File | Route | Connector turns | Pickup-return turn onto aisle |
| --- | --- | --- | --- |
| `a_upper_full_test.py` | A1U..A6U -> down ramp -> polarity-selected loading area -> home | RIGHT, then LEFT | LEFT after backing to a side marker |
| `b_lower_full_test.py` | B1L..B6L -> Loading 3 -> home | RIGHT, then LEFT | RIGHT |
| `b_upper_full_test.py` | B1U..B6U -> down ramp -> Loading 4 -> home | LEFT, then RIGHT | LEFT |

Begin facing the ramp inside the start box at `1111`. In the AU full test,
press and release GP22 with magnets away from the sensor for Hall calibration.
After the five-second ramp lock, the first fresh left row selects A1U. The
test uses the joint mission's Hall probe and destination selection. Press GP22
to stop. The run writes its Hall summary and recent wheel commands to
`last_route.log` after stopping.

For the BL and BU full tests, type `start`; each selects bay 6 by default.
BU follows the box-exit sequence before counting upper rows. BL mirrors
AL's 600 ms forward approach and initial turn, timed from the first powered
straight command. Reset to the start pose before the next test.

All three inherit the AL 1,800 ms connector
reverse, fixed 800 ms advance, front-only quarter-turn alignment,
guarded spur-end confirmation, stopped final pickup, profile-configured pickup return
and fresh side-triggered aisle re-entry. Physical turn directions are reflected
by the rack/level geometry. Upper box-edge/ramp descent and the distinct Loading
2/3/4 paths remain profile-specific. Initial opening is 180 degrees; wheel output
logs show signed physical commands. Shared tuning remains under `AL_BAY_LINK_*`
and `AL_PICKUP_TURN_*` in `a_lower_test.py`; these settings now serve all four
profiles despite their original AL prefix. The original core defaults are not
mutated. BL now uses `PICKUP_TURN_CONTACTS = 3` in `b_lower_test.py`; AL, AU and
BU retain four. Both BL serial entries apply the same per-instance setting,
without changing the shared default. The three-route console revision is
`competition-routes-v9-spur-end-guard`.

Rebuild or verify these bundles with:

```text
python -B -m tools.build_competition_routes
python -B -m tools.build_competition_routes --check
python -B -m unittest discover -s tests -p test_competition_ported_routes.py -v
```

On 25 November all 372 desktop tests passed. Nine port checks exercise
modular and bundled routes, short segments at every bay, upper box/ramp markers,
Loading 2/3/4 and home, mirror directions, straight reverse, each route's front-contact target
despite side interference, missing-contact stop, import safety and tick wraparound.
Two of these checks cover a two-second delay before BL's first motor update,
exact 600 ms powered approach, mirrored RIGHT output, tick wraparound and a
latched stop before pivoting. The framework simulation and all five generated-source checks passed. No Pico
upload or new firmware/physical compatibility is established for the three bundles.

## BL area-entry serial test

Open `b_lower_area_test.py`, use **MicroPico Run** and type `start`. Begin on the
right lower main aisle before B1L, facing north, with only the two fronts HIGH
(`1100`). The first stable LEFT signal enters B1L, without the box departure,
initial RIGHT turn or initial three-branch count. This entry mirrors the AL
`loading_area_test.py` pose and uses the shared A lower rack-link logic with
the turns mirrored for B lower.

The five links between B1L and B6L use the following sequence.

1. Reverse for 1,800 ms with both wheels at 61%.
2. Pivot RIGHT in place until the front pair is reacquired and confirmed HIGH for two samples. Side lights are ignored.
3. Drive straight for 800 ms on each link from B1L through B6L. The lights do not affect this crossing.
4. Pivot LEFT in place and reacquire a confirmed front pair. Then begin following the next spur.

The area entry uses the same GP26 Hall sensor and pickup decision as
`polarity_competition.py`. Keep boxes away from the sensor at startup to measure
the no-magnet baseline. At each bay end the robot drives forward for 200 ms,
stops for 100 ms to settle and read the sensor, then backs up for 200 ms.
An empty bay is skipped. The first magnet with a free
destination is picked up. South normally uses Loading 3 in the same aisle. North
uses Loading 1 or 2, following the polarity mission's corner and bottom-line
crossing triggers.

At the selected bay, stop and close the gripper, wait two seconds, then reverse
straight at 60%. The in-place pickup turn uses only the front
pair and follows the A lower four-contact rule. The left wheel is commanded at
-60% duty and the right wheel at +60% duty until the fourth confirmed front-pair
HIGH, which starts forward travel out of the spur. Each HIGH requires two
consecutive samples, and both fronts must stay LOW for at least 100 ms between
contacts. The pivot continues while confirming contacts and stops if the turn
times out or the operator requests stop.
A new side crossing starts the RIGHT turn onto the main aisle. After both sides stay clear
for 2 s, pass Loading 4 and take the next RIGHT branch into Loading 3. The vehicle turns RIGHT,
releases, reverses, exits LEFT and returns home. LEFT-only branch
signals cannot select this unloading destination. `UNLOAD_SIDE = "RIGHT"` in
`b_lower_test.py` sets this branch direction. Both wheels reverse at 60%
until a side sensor confirms the main line.

The area, full and modular BL entries advance the bay index when the LEFT pivot
confirms the front pair. Missing link feedback times out.
GP22/Ctrl+C stop; another run requires a deliberate new start. No project files
need to be uploaded. The area console revision ends in `first-left-area-hall-approach`.

`tools.build_competition_routes` now rebuilds/checks this entry along with the
three full-route bundles. All 372 desktop tests passed, including five BL area
checks for complete short-spur pickup/unload/home with tick wraparound, first-left
filtering, invalid/missing entry feedback and a latched stop during claw close.
The existing fresh-interpreter import check also includes this bundle. Framework
simulation, all six generated-source checks and diff checks passed. The new BL
area entry still needs vehicle testing; no upload or remote update was performed.

## Full AL serial test with validated rack links

The user reported the standalone rack-area manoeuvres working on the vehicle.
They are now part of `a_lower_test.py`, including corrected 1,800 ms reverses,
LEFT alignment, fixed 800 ms advances and in-place
RIGHT turns on confirmed front-pair reacquisition. The standalone area test uses
the same implementation. All four routes now share these manoeuvres; no global
core settings are changed.

For serial testing without updating Pico files, open `a_lower_full_test.py`, use
**MicroPico Run**, place the vehicle in the start box facing the ramp with all
four sensors HIGH (`1111`), and type `start`. The complete route retains the
600 ms startup approach, initial LEFT turn, ignored departure crossing, RIGHT
corner and third RIGHT branch into A1L. It scans A1L..A6L, commands pickup at A6L,
releases at Loading 1 and returns to the original finish marker. GP22 or Ctrl+C
stops. This bundle contains its dependencies and does not write files to the Pico.
The modular `a_lower_test.py` remains available when its current dependencies are
on the board. The console full-route revision is
`competition-a-lower-v10-spur-end-guard`.

On 25 November the user confirmed the independent four-contact pickup turn and
side-triggered return segment working. The full AL bundle uses the same controller
and manoeuvre definitions; 16 integration/return checks and source comparisons
passed when preparing the complete-route test. The user subsequently reported
the AL full route working before requesting the AU/BL/BU port.

At every AL bay, successful entry alignment supplies line evidence even if the remaining
straight segment is shorter than 800 ms. Three consecutive samples with both
fronts LOW stop and select the bay-end action, regardless of side inputs.
A1L..A5L start the next corrected-reverse connector; A6L selects its pickup.
Live front-pair HIGH while following also supplies this evidence. A transition
without confirmed line evidence retains the previous minimum-time recovery gate.
The selected A6L pickup closes while stopped immediately, without the former
300 ms forward approach, waits two seconds and starts the existing
reverse/180-degree departure. Brief front flicker resets the end confirmation;
ordinary main-aisle line-loss protection remains enabled.

After a selected AL pickup, reverse for 1,700 ms at 61% duty on both wheels.
The following mirrored in-place turn reads only the front pair: confirmed
HIGH -> both LOW -> HIGH -> both LOW -> HIGH -> both LOW -> HIGH. Each HIGH
requires `TURN_FRONT_PAIR_CONFIRMATIONS = 2` consecutive live both-front readings;
each separating LOW must last the existing `PIVOT_DARK_MS`. The first HIGH may
be the line visible when rotation begins. Side inputs never affect this action.
The pause before spinning, minimum turn time and timeout still apply.
There is no late two-contact shortcut or 400 ms line-contact merge in this AL
pickup turn. It keeps spinning through the fourth pair confirmation, then
resumes forward steering on the return spur.
Contact 4/4 ends rotation; it does not initiate the main-aisle LEFT turn.
Afterwards, ignore side inputs held over from rotation until both sides clear.
New left/right observations within the existing side-pair window identify the
main aisle and start the LEFT pivot for AL. The other profiles mirror this action
as shown above; unloading topology is unchanged. Logs show
`Pickup front-only turn: front contact 1/4` through `4/4`.

Both serial bundles are rebuilt/checked by `python -B -m tools.build_loading_area_test`
and its `--check` option. The new full AL integration still needs a vehicle run;
the reported area-test result does not establish whole-route acceptance.

## Standalone first-right-entry test

Open `Competition/loading_area_test.py` and use **MicroPico Run** to execute it
through the existing serial REPL. This file is self-contained; it does not need
new on-board copies of the modular route files. It does not write board files.
Type `start` in the console when ready; `q` exits the prompt.

Place the vehicle on the left lower main aisle just before A1L, facing north,
with only the front pair HIGH (`1100`). This starting pose is different from the
normal box/ramp-facing test. After the existing stopped claw preparation at
180 degrees, follow straight. The first RIGHT HIGH signal, confirmed across
three samples, selects the A1L right turn; left-side input does not veto it.
There is no box departure, initial left turn or three-branch count in this test.

The test then runs A1L through A6L with the direct adjacent-spur connectors,
commands the A6L test pickup, returns to Loading 1 for release and finishes at
the existing home marker. Sensor pins, turn guards, the final 180-degree action,
gripper timing and stop inputs come from the current Competition sources.
GP22 and Ctrl+C stop; another run requires a deliberate new start and known pose.

AL and its standalone test drive both wheels at 60% during straight reverse.
Runtime output includes signed physical left and right commands.

In this standalone test, each adjacent-bay connector reverses for 1,800 ms,
then starts its first pivot without waiting for a
stable front pair. Dark or flickering front readings cannot block that transition.
The existing stopped pause is separate from the 2.7 seconds of reverse drive.
After each LEFT pivot confirms both fronts HIGH, drive forward for the current
link duration regardless of the dark/side pattern, stop, then pivot RIGHT in place
without an axle-forward approach. That turn must leave its starting line and
confirm the front pair HIGH again after the existing minimum turn guard. Side
readings do not veto completion. Resume the original straight correction on the
next spur until its front-pair line-end detection. This repeats for all five
adjacent-spur links; the final pickup/delivery/home actions remain unchanged.
All five links use `AL_BAY_LINK_FORWARD_MS = 800` from `a_lower_test.py`.
`AL_BAY_LINK_REVERSE_MS = 1800` sets the straight reverse duration.
Each action captures its own duration; a fresh run starts at 800 ms.
The console logs the link number and duration before reversing.
AL's `_bay_link` passes its policy directly to the shared action; the other three
route entries now inherit it. The area-test console revision is
`loading-area-single-v10-spur-end-guard`.

This area-entry bundle includes the guarded A6L approach and the entire return
sequence: confirmed front-pair LOW at A6L, stopped CLOSE with the two-second
wait, original reverse/180-degree departure, main-aisle return, Loading 1 release
and the home marker. It does not finish at A6L or at the main aisle. The startup
log identifies the selected test pickup; no magnetic or secured-grip feedback
has been added. Start before A1L at `1100`, rather than in the start box.

This file is generated from the current shared actions, map, AL controller and
the standalone entry template. Make changes in the sources/template, then run:

```text
python -B -m tools.build_loading_area_test
python -B -m tools.build_loading_area_test --check
python -B -m unittest discover -s tests -p test_loading_area_test.py -v
```

The generator lives under `tools/` and runs on the desktop. The generated file
uses no CPython tooling on the Pico. Do not edit its copied definitions by hand.
On 24 November all 358 desktop tests passed, including 19 standalone checks for
the complete route, tick wraparound, entry filtering/timeouts, reverse-power
direction/fade/clamping, unchanged pivots and wheel stops, stop latching, invalid
input, import safety without project dependencies and deterministic rebuilding.
The timed connector checks cover absent/flickering front readings, continued
straight reverse, exact durations, a right pivot with no forward approach,
departure/reacquisition despite side interference, tick wraparound and latched stops.
All five fixed-duration advance boundaries, duration validation and a fresh-run
reset to 800 ms are covered.
Nine integration checks additionally cover the full AL bundle, full/area
wheel-command equivalence, stops and servo faults, isolation of other routes,
short A6L line-end pickup and flicker/side interference.
They include short segments at all six bays through pickup/unload/home for
the modular AL controller and both single files, plus the observed A5L pattern
and rejection of an unconfirmed/flickering end.
Area-entry regressions also cover short-A6L pickup through unloading/home under
side interference and tick wraparound, plus stop during the A6L close wait.
Seven front-only pickup-turn checks cover four separated contacts with all side
patterns, short-gap/single-front flicker, continued rotation after contact two,
the retained minimum/timeout and the subsequent forward/LEFT main-aisle handoff.
The fourth turn contact requires a fresh dark gap and confirmed front pair,
rejecting held contact three, side interference and short flicker. Afterwards,
only a fresh side crossing triggers the main-aisle turn. Missing turn contact
four or prolonged return line loss retains bounded, latched stop protection.
The previous revision stopped on the vehicle while waiting for a stable front
pair after reversing. This revised file has not been uploaded or physically tested.

## Combined first competition

Run `first_competition.py`, position the vehicle facing the ramp at `1111`,
then press and release GP22 once. The Hall mission runs A lower, B lower, A upper,
then B upper. On the return from the A side, the last left turn puts the vehicle
on the bottom line. Follow it straight past the first three left-sensor markers
through the starting box. After the third marker clears, use the same corner
approach as at the A aisle, mirrored left. The fourth turn requires five
consecutive readings of 0010 (fronts off, left on, right off). An ordinary
left stripe with the fronts still on is passed. Once the turn reacquires the
line, start counting left
branches from zero: Loading 3, Loading 4, then B1L. An A-lower delivery on
the B side turns right after reversing out of the unloading spur. From Loading 3,
B1L is the second fresh left branch. From Loading 4 it is the first.
At B1L, the loaded turn resumes forward motion on the first reading from either
front sensor after both have gone dark. B2L through B6L retain the three-contact
turn in the competition mission.
On return to the start box before an upper round, advance 0.50 s, pause 0.15 s,
then pivot to face the ramp and check for green.
After B upper comes home, the mission stops and reports whether all four
loading areas have a completed dropoff sequence.

Each completed route explicitly sets `route_complete`. Printed messages and a
stopped controller do not grant permission to start another round. Any route,
reset, sensor or servo failure stops the combined mission. A stop remains
latched; the last servo command is retained. A completed-round counter records
route execution, not secured packages, verified releases or official points.

| Fixed-route test harness home reset setting in `first_competition.py` | Default |
| --- | --- |
| `HOME_RESET_REVERSE_DUTY` | 0.60, shared reverse duty |
| `HOME_RESET_TIMEOUT_MS` | 4,000 ms after the pivot to find the start pose |
| `HOME_RESET_CONFIRMATIONS` | 3 consecutive all-HIGH readings |
| `HOME_RESET_AXLE_MS` | Existing `AXLE_ALIGN_MS` before the original pivot |

The original pivot pause, dark departure, front-pair reacquisition and timeout
remain active. After reorientation, both wheels reverse until all four sensors
are HIGH. Stop on the first candidate while confirming, so the vehicle does not
back through the target. If the pose disappears during preparation, stop rather
than starting the next round. These reset settings and marker assumptions need
vehicle calibration; a timeout does not establish a heading or a starting pose.

The combined entry uses `PolarityMission` with the shared A lower controller
and the current A upper, B lower and B upper profiles. Re-run the four-round
replay after a route change. The programmatic fixed-route test harness accepts
a detector or four `test_pickup_bays` overrides through `CompetitionMission`
or `run_competition`.

## Current physical route

Patterns below are **FL/FR/SL/SR**, in physical robot coordinates. White is 1;
black is 0. The front-right sensor is GP19, not a rear sensor.

1. Begin at `1111`, facing the ramp. After the existing gripper preparation,
   drive straight for `START_FORWARD_MS = 600` in `a_lower_test.py`, then pivot
   LEFT without another axle approach. Pivot timers start after the forward drive.
   Require an observed `0000`, then both front sensors HIGH for two consecutive
   samples before driving west. Side inputs are ignored at this AL start turn;
   `1100`, `1101`, `1110` and `1111` are all accepted. The original pivot minimum,
   pause and timeout still apply. B lower mirrors this front-only startup.
2. Consume each side sensor's first HIGH observation after this alignment as
   the box-exit crossing. Left/right may light together or in either order, with
   a gap between flashes. Neither first flash is a corner. Both sides must have
   been observed, then both clear stably before enabling the first corner. Front steering stays active. The
   original three-second side-turn guard starts when forward departure begins.
3. At the first corner, both front sensors must be LOW and only the right side
   HIGH for five samples. Pivot RIGHT onto the left lower aisle, heading north.
4. Count stable RIGHT branches: Loading 2 is 1, Loading 1 is 2, A1L is 3.
   Pivot RIGHT into A1L and begin following the spur after alignment. A fresh
   loss of both front sensors can mark the end after the visible-line checks below.
5. Use the adjacent-spur connector. Reverse for 1,800 ms with both wheels at 61%,
   pivot RIGHT without a reverse-end front-pair gate, then advance
   for 800 ms after confirmed front-pair HIGH. Stop and pivot LEFT in place
   until the front pair reacquires the line after the original turn guards.
   Both pivots ignore side interference. This enters A2L without returning to
   the main aisle. Later links turn LEFT then RIGHT and advance for
   800 ms each for A3L..A6L;
   no all-dark advance gate is used. No claw close is
   commanded at the first five empty test bays.
6. Enter A6L in the same way. After confirming forward line travel, a fresh loss of both
   front inputs must last for three consecutive samples to confirm the end.
   Stop, close the claw without an extra forward approach and keep the wheels
   stopped for the 2,000 ms close wait.
   Then reverse for 1,700 ms and use the mirrored front-only
   four-contact front-only return turn described above.
   Tilt up only after the turn is complete. These are commanded actions;
   no sensor establishes a secure grip.
7. Returning from A6L after the fourth front contact, drive forward, clear any
   side contacts from the turn, then detect both sides again and pivot LEFT onto
   the main aisle, heading south. Count
   LEFT branches A5L, A4L, A3L, A2L, A1L, Loading 1. Enter Loading 1 on branch 6
   with a LEFT pivot.
8. Preserve the current dropoff sequence: drive forward 900 ms, stop and tilt
   down, open after 1,500 ms, then reverse 300 ms after opening. In reverse,
   each wheel stops as its own physical side sensor confirms the main line.
   Pivot RIGHT onto the aisle heading south. The timed open is not release
   verification.
9. Pass Loading 2. At the lower corner, require both fronts LOW and only the
   left side HIGH, then pivot LEFT, heading east towards home.
10. Preserve the mirrored finish signature: confirm a new both-side HIGH
    crossing, then stop after stable `1110`. This is the route-test marker;
    it does not prove full vehicle entry into the finish box.

LEFT and RIGHT in runtime logs are physical directions. Mirroring swaps both
front/side input pairs and the two wheel commands for the original manoeuvres;
it does not swap the actual GPIO wiring. Straight steering uses the unchanged
physical front-sensor correction formula, ramp and fade.

## Direct adjacent-spur scan (24 November)

This change applies to rack scanning, not to the final Loading 1-4 release
manoeuvres. Only the first rack spur is entered by counting main-aisle branches.
All four routes use the validated per-action settings described below.
After each unselected bay 1-5, link directly to the next bay at the rack end:

1. After the entry turn, count time between successive forward-follow samples
   with at least one front sensor HIGH. Accumulate 800 ms and observe both fronts
   HIGH together at least once during forward following. Ignore the turn's final
   reading. Three consecutive both-LOW samples then confirm the spur end. Start
   counting again at each bay. Early dropouts retain the existing recovery
   behaviour. The GP22 mission saves one summary per visited bay in
   `last_route.log`, including whether the probe started and, if sampled,
   its baseline, voltage and classification.
2. Use the original stopped pause, then reverse both wheels for **1,800 ms**
   at 60%. Begin the first pivot without a reverse-end front gate.
3. Turn towards the next row, using the original pivot's departure, dark guard,
   minimum time and timeout. Ignore both side inputs. Require the live front
   pair HIGH for three consecutive samples; stop while confirming.
4. Drive forward for **800 ms** on links 1 through 5,
   regardless of the dark/side pattern. This bounded crossing uses straight commands;
   ordinary line-loss,
   corner detection and front steering do not take over the connector.
5. Stop and pivot in the opposite direction until both fronts are HIGH for
   three samples, ignoring side interference. This connector uses no axle approach and no
   extra timed turn after finding the line. Advance the bay index only after
   this feedback, then resume the existing front steering on the next spur.

| Rack / level | Direction entering the spur | First connector turn | Second connector turn |
| --- | --- | --- | --- |
| A lower, all links | East | LEFT | RIGHT |
| B lower | West | RIGHT | LEFT |
| A upper | West | RIGHT | LEFT |
| B upper | East | LEFT | RIGHT |

Upper bays are approached from the centre, so the rack letter alone does not
determine the turn directions. The A1L direction change awaits vehicle validation.
If A6L is empty, reverse straight and start the turnaround to the left.
At the selected bay 6, close while stopped without the extra forward approach.
Wait two seconds, then reverse and complete the pickup turn. Modular and full
BL use three confirmed front contacts. AL, AU, BU and the BL area entry use four.
Earlier selections keep the previous approach before the same close/return action.
Drive to the main aisle and
follow the existing delivery/home route. No magnetic sensor hardware is added.

Active route settings come from `a_lower_test.py`; the low-level core still has
its original fallback defaults for callers that do not pass a route policy.

| Parameter | Default |
| --- | --- |
| `AL_BAY_LINK_REVERSE_MS` | 1,800 ms of reverse motor output, after the existing pause |
| `BAY_LINK_REVERSE_DUTY` | Shared reverse duty, 0.60 |
| `AL_BAY_LINK_FORWARD_MS` | 800 ms for every straight gap crossing |
| `AL_PICKUP_TURN_CONTACTS` | 4 front-pair bright segments before straight return |
| `BAY_LINK_FORWARD_TIMEOUT_MS` | 5,000 ms maximum forward gap crossing |
| `BAY_LINK_CONFIRMATIONS` | 3 consecutive samples |

Quarter-turn duty, dark guard, minimum and timeout come from the preserved
`PIVOT_*` settings. Ordinary bay following, its steering ramp/fade and the final
pickup return uses the per-route contact-count wrapper. The direct connector is shared by all four
independent tests and the combined entry. Stop or any phase timeout prevents
bay advancement; no elapsed-time rule fabricates a successfully aligned bay.
The mirrored connector geometry and 2.7-second reverse need AU/BL/BU vehicle testing.

## Configuration and retained actions

| Setting / interface | Current value and meaning |
| --- | --- |
| `TEST_PICKUP_BAY` in `a_lower_test.py` | `6`, explicitly requested for this test. It is a test choice, not magnetic detection. `None` visits all bays without closing or releasing. |
| Optional `detector(bay_name)` | Supply to `CompetitionController` / `run_route` later. `True` selects a magnetic box; `False` continues searching; uncertain or invalid results stop. A selected bay skips later bays and returns to Loading 1 using a map-derived branch count. No Hall GPIO or thresholds are configured yet. |
| `LEG_TIMEOUT_MS` in the entry | 60,000 ms per following stage, provisional. An absent expected event stops; elapsed time never establishes arrival. Original manoeuvre timeouts still bound each action. |
| `SENSOR_GPIOS` in the preserved support | FL20, FR19, SL21, SR18. |
| Drive mapping in the support | Left DIR7/PWM6 with powered forward sign `+1`; right DIR4/PWM5 with forward sign `+1`, as in the latest vehicle-tuned entry. No polarity changes. |
| Servo settings in the support | Claw GP15, open 180 degrees, closed 195 degrees; tilt GP13, down 15 degrees, carry 0 degrees. AL also sets `START_GRIPPER_OPEN_DEG = 180` in its console entry so serial execution uses the new angle even with an older cached support module. |
| Speed / timing settings in the support | Main following 0.85, bay following 0.60, pivot 0.55, reverse 0.60. |

The copied `_Pivot`, `_PivotPlus`, `_Turnaround`, `_BayExit`, `_ForwardThen`,
`_GripThenMove`, servo and motor support are unmodified. The new controller
selects when to call them. The startup alignment and multi-bay sequencing are
new. Mirror geometry, axle timing and the old right-side 180-degree contact
calibration still require physical validation on the A side.

## Planned complete mission and remaining work

`field_map.MISSION_ORDER` records the user's requested order:

| Round | Search in ascending order; stop on a selected magnetic box | Destination | Execution status |
| --- | --- | --- | --- |
| 1 | A1L through A6L | Loading 1 | Route test implemented; A6L is the explicit test pickup. |
| 2 | A1U through A6U, using the centre ramp | Loading 2 | The modular route test defaults to A6U. The AU full test uses Hall detection and polarity-based delivery. |
| 3 | B1L through B6L | Loading 3 | Separate test implemented; B6L is the default test pickup. |
| 4 | B1U through B6U, using the centre ramp | Loading 4 | Separate test implemented; B6U is the default test pickup. |

The complete mission still needs calibrated magnetic/presence detection,
physical grip/release evidence, physical ramp validation and physical acceptance of round transitions. This fixed
destination order is the team's current requested test plan. The course's
polarity-specific depot and indication rules remain separate; this route test
does not claim to implement or resolve them.

## Additional route sequences

The three new entries default to `TEST_PICKUP_BAY = 6`. Bays 1 through 5 are
visited without closing the claw; bay 6 closes while stopped, waits two seconds,
reverses, completes its configured pickup turnaround and tilts up (BL three
contacts, AU/BU four).
The optional detector interface can choose an earlier bay and stop further
searching; uncertain readings stop. Test selection is never called Hall evidence.

| Entry | Outbound and search | Return and dropoff |
| --- | --- | --- |
| `b_lower_test.py` | From ramp-facing `1111`, drive forward 600 ms, then pivot RIGHT through `0000` to confirmed front-pair HIGH. Ignore the departure crossing; at the right outer corner pivot LEFT north. Count LEFT branches: Loading 3, Loading 4, B1L. Enter B1L on branch 3, then use RIGHT/LEFT direct connectors and a final slow RIGHT trim to FL=1/FR=0 through B6L. | At B6L exit pivot RIGHT south. After a 2 s gap with both sides clear, pass Loading 4 and enter Loading 3 on the next RIGHT branch. After release/reverse, pivot LEFT south; at the home corner pivot RIGHT west. Finish at stable `1101` after a new both-side crossing. |
| `a_upper_test.py` | Drive north from `1111`. Require sides clear, both sides HIGH at the box exit, then sides clear again before counting. The first fresh LEFT branch is A1U; both sides may be HIGH at this upper row. Enter LEFT, then use RIGHT/LEFT direct connectors through A6U. | After pickup, reverse to the main aisle, advance 600 ms and turn LEFT south. Count five upper rows, then the box upper edge; do not turn there. Clear it and observe the next both-side crossing at the start baseline. Turn RIGHT west, then RIGHT north at the left outer corner. Enter Loading 2 on its first RIGHT branch. Release/reverse, pivot RIGHT south, then LEFT east at the home corner. Finish at stable `1110` after a new both-side crossing. |
| `b_upper_test.py` | Same box/ramp departure. The first fresh RIGHT branch is B1U. Enter RIGHT, then use LEFT/RIGHT direct connectors through B6U. | At B6U exit turn LEFT south. Count five upper rows, then pass the box upper edge and turn LEFT east only at the next baseline crossing. At the right outer corner pivot LEFT north. Skip Loading 3; enter Loading 4 on the second LEFT branch. Release/reverse, pivot LEFT south, then RIGHT west at the home corner. Finish at stable `1101` after a new both-side crossing. |

If pickup is selected at bay k instead of bay 6, the descending upper-row count
is k-1; k=1 proceeds directly towards the box edge. From any B lower bay, the first two fresh right branches after the
2 s clear gap are Loading 4 and Loading 3, respectively.

The upper startup sequence is **initial all HIGH -> side sensors LOW -> each
side's first HIGH (exit box, together or staggered) -> sides LOW -> ramp**.
The 24 November departure refinement latches left/right observations separately;
the same stable-clearance and row-count gates still apply. Return/finish marker
requirements remain unchanged.
After the last upper rack row is counted on descent, the robot follows the line
for three seconds before accepting a fresh start-box edge. A marker that starts
inside this interval must clear before another can count. The next crossing
after the box edge and a clear interval is the home baseline. These two crossings must remain
distinct on the vehicle. Neither time alone nor the first box edge establishes
arrival at the baseline. Missing expected crossings produce a bounded stop.

The two upper entries expose `RAMP_FOLLOW_DUTY = 0.60`, provisionally reusing the
existing bay duty on the ramp approach/descent. This is not a measured ramp
setting or a slope detector. Actual slope handling, traction, stopping and the
180-degree contact calibration must be tested. The lower B entry does not use
a ramp duty. All three entries expose `LEG_TIMEOUT_MS`; other wheel, servo and
manoeuvre settings still come from the preserved support file.

## Verification and vehicle acceptance

```text
python -B -m unittest discover -s tests -p test_competition.py -v
python -B -m unittest discover -s tests -p test_competition_routes.py -v
python -B -m unittest discover -s tests -p test_first_competition.py -v
python -B -m unittest discover -s tests -p test_bay_links.py -v
python -B -m unittest discover -s tests -p test_competition_ported_routes.py -v
python -B -m tools.build_loading_area_test --check
python -B -m tools.build_competition_routes --check
python -B -m unittest discover -s tests -v
python -B -m tools.simulate
```

The Competition checks replay all six bays with A6L close, Loading 1 open and
return; an earlier selected bay; no-pickup mode; mirrored wheel/servo/timer
equivalence; steering; noisy markers; initial alignment; minimum spur travel;
missing-line and missing-junction timeouts; uncertain detection; latched stop;
servo failure; and tick wraparound. The preservation check compares the original
function/class syntax trees, excluding the intentionally replaced board entry.
The root delivery simulation exercises the existing framework, not this route.

Before an independent run, verify on the chassis:

- [ ] `1111 -> 0000 -> 11xx` reaches the intended AL initial heading and the next
  both-side crossing is ignored.
- [ ] Physical RIGHT pivots head north, then into A1L on the third branch.
- [ ] Five adjacent-spur connectors advance exactly one row each, with the
  expected turn directions and no intervening main-aisle return.
- [ ] The final A-side reverse/180 turn reacquires its own spur, and its
  main-line exit cannot be mistaken for an adjacent bay line.
- [ ] The first spur branch and all six bay labels match their physical rows.
- [ ] A6L safely closes, waits, turns and lifts the fitted claw.
- [ ] The sixth LEFT branch on return is Loading 1; release and reverse are safe.
- [ ] The final LEFT corner and mirrored finish marker stop at the intended pose.
- [ ] GP22 and Ctrl+C stop in travel, pivot, servo wait and reverse.

The additional route suite checks all three complete routes, every possible
earlier selected bay, no-pickup mode, bilateral row counting, box-edge exclusion
in both directions, correct loading branches, isolated profiles, invalid
readings, servo faults, stops, missing crossings and tick wraparound. The combined
suite also runs the four real controllers consecutively with three home resets,
checks exact preparation waits, failed resets, false success messages, latched
stops, servo/sensor errors and failed shutdown reporting. It verifies that script
and package execution use a single shared action module. Desktop test counts are
recorded in `../docs/STATUS.md`.

Before upper tests, also check on the vehicle:

- [ ] The departure box edge is ignored and the next upper row is row 1.
- [ ] Side sensors reliably clear between adjacent upper rows and both box
  crossings; a bilateral row counts once.
- [ ] Descending reaches the box upper edge first and the baseline second.
- [ ] The provisional ramp duty, stop response and carried load are acceptable.
- [ ] A upper reaches Loading 2 on outer branch 1; B upper reaches Loading 4
  on outer branch 2. B lower reaches Loading 3, not Loading 4.
- [ ] Home resets turn towards the ramp and reacquire the intended all-HIGH
  origin without backing into another marker; confirm all three transitions.
- [ ] GP22 stops during a home pivot, reverse and next-round preparation.

Desktop checks do not establish physical compatibility, magnetic detection,
load security or accurate 90/180-degree rotation. MicroPython compilation and
Pico execution of the new entries remain pending.

On 24 November, all 316 desktop tests passed, including 16 focused direct-link
checks and the four-round replay with 20 direct connectors. Tests cover exact
reverse duration, front/side interference, minimum advance, stable all-dark and
`1100` signatures, per-phase timeouts, all route mirrors, stops in every phase,
bay-index retention, resumption of front steering and tick wraparound. The
original action-definition preservation check still passes. These local changes
have not been pushed or uploaded to the Pico.
