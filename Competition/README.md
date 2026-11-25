# Competition route development

Local baseline: remote main `ed9ef20`, fetched on 23 November 2026. Four separate
route test entries and the combined `first_competition.py` entry are available.
The combined entry chains Loading 1, 2, 3 and 4 with sensor-confirmed home resets.
The user reported the AL full route working. AU, BL, BU and combined round
transitions still require physical acceptance of the current local revisions.
See `../docs/STATUS.md` for the separate Pico syntax/import checks. Publishing
the code does not establish physical acceptance.

## Files and upload selection

| File | Role |
| --- | --- |
| `a_lower_test.py` | **Run this file** for the new A1L through A6L test. Console `start` begins one run. |
| `a_lower_full_test.py` | **Self-contained full AL serial test.** Starts in the box at `1111`, includes the validated rack links, A6L pickup, Loading 1 and home; no on-board project dependencies. |
| `a_upper_full_test.py` | **Self-contained AU serial test.** A1U..A6U, ramp descent, Loading 2 and home. |
| `b_lower_full_test.py` | **Self-contained BL serial test.** B1L..B6L, Loading 3 and home. |
| `b_lower_area_test.py` | **Self-contained BL area-entry test.** Begin before B1L at `1100`; first stable LEFT enters B1L, then B6L pickup, Loading 3 release and home. |
| `b_upper_full_test.py` | **Self-contained BU serial test.** B1U..B6U, ramp descent, Loading 4 and home. |
| `a_upper_test.py` | Run A1U through A6U, descend to the start baseline, then Loading 2 and home. |
| `b_lower_test.py` | Run B1L through B6L, then Loading 3 and home. |
| `b_upper_test.py` | Run B1U through B6U, descend to the start baseline, then Loading 4 and home. |
| `route_common.py` | Shared sequencer and board entry for the three additional tests and the combined entry. Imports the A-lower helpers without running that route. |
| `field_map.py` | Reusable symbolic topology: all 24 rack locations, four loading areas, three aisles, ramp, box edge and home. Also records the planned round order. No physical dimensions are required. |
| `first_competition.py` | **Full four-round entry** and the shared action library, renamed from the Competition copy of `slow_line_drive_gripper.py`. The original action/steering/servo/motor definitions remain unchanged; the board entry now runs the combined mission. The original file outside Competition is untouched. |
| `loading_area_test.py` | **Self-contained AL rack-area test.** Begin at `1100` before A1L; the first stable RIGHT signal enters the rack route. Includes reverse steering and all required definitions; no project files are imported. |

For A lower, copy `a_lower_test.py`, `field_map.py` and
`first_competition.py` together to the Pico root. For any additional route,
also copy `route_common.py` and the chosen test entry. Alternatively, copy all
seven modular files listed above (excluding all self-contained bundles) to the Pico root and run exactly one of the
four `*_test.py` entries, or `first_competition.py` for all rounds. The test entry files contain their own route
profile and test parameters; the action implementation stays shared.
Do not execute `route_common.py`. For the combined run, all seven Python files
are required together; `first_competition.py` is an entry plus shared definitions,
not an upload-only standalone bundle. Do not rename the entry to
`main.py` for now: startup remains deliberate through the console. A desktop
Python interpreter cannot drive the Pico's `machine` module.

Place the vehicle facing the ramp with all four sensors HIGH. Start the entry
in the Pico interpreter, then type `start`. The claw opens and tilts down while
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
  start (keep boxes away from the sensor); a rise of 0.1 V or more is north, a fall
  of 0.1 V or more is south (`HALL_THRESHOLD_V`).
- Racks run in the usual order (A lower, A upper, B lower, B upper). At each bay end
  the robot drives 0.2 s further in (`HALL_APPROACH_MS`), reads the sensor, backs up the
  same 0.2 s, then picks up at the first magnet or moves on to the next bay.
- North goes to a free Loading 1/2 (left), south to a free Loading 3/4 (right).
  A rack's usual loading area is used if it is on that side and free.
- Upper racks turn towards the polarity side at the ramp base (existing outer-aisle
  path). A lower-rack box for the other side is carried to its aisle corner, pivots
  along the bottom line through home, and enters the other aisle with the existing
  outer-corner and loading stages.
- Between rounds the home reset turns from the side the round actually finished on.
- The gripper opens to 175 degrees (`POLARITY_GRIPPER_OPEN_DEG`), as in the routes; 170 and 173 were too wide.
- After a dropoff, the pivot back onto the main line keeps turning 150 ms after finding
  it (`DROPOFF_EXIT_EXTRA_MS`); it stopped short on 25 November.
- The 180-degree turns get 12 s (`POLARITY_TURN_180_TIMEOUT_MS`) instead of 8 s; with a
  box the pickup turn timed out partway round on 25 November.
- Upper racks climb the ramp at 0.80 (`POLARITY_RAMP_DUTY`); 0.60 stalled at the foot.
- Upper-rack pivots use 0.65 (`POLARITY_UPPER_PIVOT_DUTY`); 0.50 stalled turning into A1U.
- After an upper-rack pickup, the pivot out of the bay turns 150 ms past the line
  (`UPPER_PICKUP_EXIT_EXTRA_MS`); it stopped short on 25 November.
- `button_main()` runs the mission from the GP22 button (pin 29 to GND pin 28): press and
  release to start from `1111`, press to stop, press again to start a new run. A
  one-line `main.py` calling `polarity_competition.button_main()` runs it at power-on.
- A lower runs through the shared `RouteController` here, not its own validated
  controller; this has not yet been run on the vehicle.

Upload `polarity_competition.py` with the seven modular files (`first_competition.py`,
`a_lower_test.py`, `a_upper_test.py`, `b_lower_test.py`, `b_upper_test.py`,
`route_common.py`, `field_map.py`), run it and type `start`.
Desktop checks: `python -B -m unittest discover -s tests -p test_polarity_competition.py -v`.

## Testing the three mirrored routes (25 November)

Open exactly one of the following files and use **MicroPico Run** through the
existing serial connection. No project dependency upload is required.

| File | Route | Connector turns | Pickup-return turn onto aisle |
| --- | --- | --- | --- |
| `a_upper_full_test.py` | A1U..A6U -> down ramp -> Loading 2 -> home | RIGHT, then LEFT | RIGHT |
| `b_lower_full_test.py` | B1L..B6L -> Loading 3 -> home | RIGHT, then LEFT | RIGHT |
| `b_upper_full_test.py` | B1U..B6U -> down ramp -> Loading 4 -> home | LEFT, then RIGHT | LEFT |

For every route, begin facing the ramp inside the start box at `1111` and type
`start`. Reset the vehicle to that pose before testing another file. AU and BU
go straight through the box-exit sequence before counting upper rows; BL mirrors
AL's 600 ms forward approach and initial turn. BL's approach timer starts on its
first powered straight command, so a delayed first control tick or console output
cannot consume that travel interval. It drives both wheels forward for the full
600 ms, then begins the original stopped pause and RIGHT pivot. The default selected pickup is
bay 6 on each route. GP22 or Ctrl+C stops; no file writes or reboot are performed
by these serial entries.

All three now inherit the validated AL reverse steering, 2,700 ms connector
reverse, progressive 1,200..1,600 ms advance, front-only quarter-turn alignment,
short-spur end confirmation, stopped final pickup, profile-configured pickup return
and fresh side-triggered aisle re-entry. Physical turn directions are reflected
by the rack/level geometry. Upper box-edge/ramp descent and the distinct Loading
2/3/4 paths remain profile-specific. Initial opening is 175 degrees; wheel output
logs show signed physical commands. Shared tuning remains under `AL_BAY_LINK_*`
and `AL_PICKUP_TURN_*` in `a_lower_test.py`; these settings now serve all four
profiles despite their original AL prefix. The original core defaults are not
mutated. BL now uses `PICKUP_TURN_CONTACTS = 3` in `b_lower_test.py`; AL, AU and
BU retain four. Both BL serial entries apply the same per-instance setting,
without changing the shared default. The three-route console revision is
`competition-routes-v7-bl-unlimited-trim`.

Rebuild or verify these bundles with:

```text
python -B -m tools.build_competition_routes
python -B -m tools.build_competition_routes --check
python -B -m unittest discover -s tests -p test_competition_ported_routes.py -v
```

On 25 November all 372 desktop tests passed. Nine port checks exercise
modular and bundled routes, short segments at every bay, upper box/ramp markers,
Loading 2/3/4 and home, mirror directions, reverse correction, each route's front-contact target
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
`loading_area_test.py` pose and uses the complete existing BL controller afterwards.

It scans B1L..B6L using corrected reverses (2,700 ms except B5L->B6L at 2,800 ms) and progressive
1,200..1,600 ms advances with RIGHT/LEFT connector pivots. At the short B6L end,
stop and close, wait three seconds, reverse, complete three front contacts while
ignoring sides, then drive forward. A new side crossing starts RIGHT onto the
main aisle; the first return branch has already been passed during re-entry,
so count six new RIGHT branches to Loading 3 and enter with a RIGHT
pivot, release, reverse/square up, exit LEFT and return home. LEFT-only branch
signals cannot select this unloading destination. `B5_LINK_REVERSE_MS = 2800`
and `UNLOAD_SIDE = "RIGHT"` in `b_lower_test.py` configure these BL-specific
choices. The right sensor can stop its own wheel independently during reverse
alignment; both side confirmations are still required before the exit pivot.
`UNLOAD_BRANCH_ADJUSTMENT = -1` records the already-passed branch without
changing the symbolic map's original branch count.

Each BL connector now adds one final alignment step: after RIGHT pivot, timed
advance and LEFT pivot to the confirmed front pair, trim RIGHT slowly until
FL=1/FR=0 is observed for three consecutive samples. Side lights are ignored.
`BAY_ENTRY_TRIM_DUTY = 0.35` commands physical left +35% / right -35%.
`BAY_ENTRY_TRIM_TIMEOUT_MS = None` disables the time limit for this trim step:
continue until the target or an operator stop. Stop while
confirming the target, then advance the bay index and resume normal straight
correction. Preserve the preceding observed front-pair alignment so a short
next spur still has valid end evidence. Without target feedback the trim keeps
running and the bay index stays pending; GP22/Ctrl+C still stop it. This extra
trim is BL-only; pickup turns and other profiles retain
their previous behaviour.
GP22/Ctrl+C stop; another run requires a deliberate new start. No project files
need to be uploaded. The console revision ends in `first-left-area-entry`.

`tools.build_competition_routes` now rebuilds/checks this entry along with the
three full-route bundles. All 372 desktop tests passed, including five BL area
checks for complete short-spur pickup/unload/home with tick wraparound, first-left
filtering, invalid/missing entry feedback and a latched stop during claw close.
The existing fresh-interpreter import check also includes this bundle. Framework
simulation, all six generated-source checks and diff checks passed. The new BL
area entry still needs vehicle testing; no upload or remote update was performed.
For the preceding B5/right-unload refinement, only 16 affected tests were run and
passed (seven BL-area and nine mirrored-route checks); the complete suite was
not rerun. They include exact B5 reverse duration, isolation from other bays/routes,
right-branch selection, actual OPEN/DOWN sequence, mirrored reverse wheel stops,
LEFT exit and home return. All generated-source checks and diff checks passed.
For the latest six-branch/entry-trim change, 19 affected checks passed (ten BL-area
and nine mirrored-route checks), including exact trim target/filtering, slow
RIGHT wheel outputs, timeout/stop, retained short-spur evidence, effective sixth
RIGHT selection and complete release/home replays. The full suite was not rerun.

The subsequent 35%-power/no-timeout refinement passed 11 BL-area checks,
including continuous trim beyond the ordinary stage deadline, target completion
after that delay and latched operator stop. Generated-source and diff checks
passed; the full suite was not rerun.

## Full AL serial test with validated rack links

The user reported the standalone rack-area manoeuvres working on the vehicle.
They are now part of `a_lower_test.py`, including corrected 2,700 ms reverses,
LEFT alignment, progressive 1,200/1,300/1,400/1,500/1,600 ms advances and in-place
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
`competition-a-lower-v9-fourth-turn-side-exit`.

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
300 ms forward approach, waits the original three seconds and starts the existing
reverse/180-degree departure. Brief front flicker resets the end confirmation;
ordinary main-aisle line-loss protection remains enabled.

After a selected AL pickup, the original reverse duration/power is retained.
The following mirrored in-place turn reads only the front pair: confirmed
HIGH -> both LOW -> HIGH -> both LOW -> HIGH -> both LOW -> HIGH. Each HIGH
requires `AL_PICKUP_TURN_CONFIRMATIONS = 3` consecutive live both-front readings;
each separating LOW must last the existing `PIVOT_DARK_MS`. The first HIGH may
be the line visible when rotation begins. Side inputs never affect this action.
The original stopped pause, minimum turn time, timeout and pivot power remain.
There is no late two-contact shortcut or 400 ms line-contact merge in this AL
pickup turn. It continues through contacts 1/4, 2/4 and 3/4, holds the fourth
pair while confirming, then resumes forward steering on the return spur.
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
175 degrees, follow straight. The first RIGHT HIGH signal, confirmed across
three samples, selects the A1L right turn; left-side input does not veto it.
There is no box departure, initial left turn or three-branch count in this test.

The test then runs A1L through A6L with the direct adjacent-spur connectors,
commands the A6L test pickup, returns to Loading 1 for release and finishes at
the existing home marker. Sensor pins, turn guards, the final 180-degree action,
gripper timing and stop inputs come from the current Competition sources.
GP22 and Ctrl+C stop; another run requires a deliberate new start and known pose.

Reverse steering is enabled in AL and this standalone test through a physical-drive
wrapper, including connector reverses, the final pickup reverse and unloading
reverse. It uses the existing front error, ramp, fade and bay correction limit.
With forward correction `L = d + s, R = d - s`, reverse uses
`L = -d + s, R = -d - s`, reversing the bias of wheel-power magnitudes.
For example, a right-only front reading increases the right wheel's reverse
magnitude and reduces the left's. Both commands remain non-positive. Pivot and
forward commands pass through; a wheel deliberately stopped during unloading
stays stopped. Runtime output includes signed physical left/right commands.
The reverse correction direction and gain still need a chassis check.

In this standalone test, each adjacent-bay connector reverses for 2,700 ms with
reverse steering active, then starts its first pivot without waiting for a
stable front pair. Dark or flickering front readings cannot block that transition.
The existing stopped pause is separate from the 2.7 seconds of reverse drive.
After each LEFT pivot confirms both fronts HIGH, drive forward for the current
link duration regardless of the dark/side pattern, stop, then pivot RIGHT in place
without an axle-forward approach. That turn must leave its starting line and
confirm the front pair HIGH again after the existing minimum turn guard. Side
readings do not veto completion. Resume the original straight correction on the
next spur until its front-pair line-end detection. This repeats for all five
adjacent-spur links; the final pickup/delivery/home actions remain unchanged.
The five link durations are A1L->A2L 1,200 ms, A2L->A3L 1,300 ms,
A3L->A4L 1,400 ms, A4L->A5L 1,500 ms and A5L->A6L 1,600 ms.
`AL_BAY_LINK_FORWARD_MS = 1200` is the first duration and
`AL_BAY_LINK_FORWARD_STEP_MS = 100` is the per-link increment in `a_lower_test.py`.
`AL_BAY_LINK_REVERSE_MS = 2700` sets the corrected reverse duration.
Each action captures its own duration; a fresh run starts at 1,200 ms.
The console logs the link number and duration before reversing.
AL's `_bay_link` passes its policy directly to the shared action; the other three
route entries now inherit it. The area-test console revision is
`loading-area-single-v9-fourth-turn-side-exit`.

This area-entry bundle includes the latest short-A6L fix and the entire return
sequence: confirmed front-pair LOW at A6L, stopped CLOSE with the three-second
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
reverse correction, exact durations, a right pivot with no forward approach,
departure/reacquisition despite side interference, tick wraparound and latched stops.
All five progressive advance boundaries, duration validation and a fresh-run
reset to 1,200 ms are covered.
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

Run `first_competition.py` and type `start` once. The order is:

1. A lower -> Loading 1 -> home marker.
2. Reorient LEFT towards the ramp, reverse to stable `1111`, open and tilt down
   for the original stopped three-second preparation, then run A upper -> Loading 2.
3. Repeat the LEFT home reset, then run B lower -> Loading 3.
4. Reorient RIGHT towards the ramp and confirm the start pose, then run B upper
   -> Loading 4 -> home marker and stop. No automatic restart follows completion.

Each completed route explicitly sets `route_complete`. Printed messages and a
stopped controller do not grant permission to start another round. Any route,
reset, sensor or servo failure stops the combined mission. A stop remains
latched; the last servo command is retained. A completed-round counter records
route execution, not secured packages, verified releases or official points.

| Home reset setting in `first_competition.py` | Default |
| --- | --- |
| `HOME_RESET_REVERSE_DUTY` | 0.30, provisional low-speed reverse |
| `HOME_RESET_TIMEOUT_MS` | 4,000 ms after the pivot to find the start pose |
| `HOME_RESET_CONFIRMATIONS` | 3 consecutive all-HIGH readings |
| `HOME_RESET_AXLE_MS` | Existing `AXLE_ALIGN_MS` before the original pivot |

The original pivot pause, dark departure, front-pair reacquisition and timeout
remain active. After reorientation, both wheels reverse until all four sensors
are HIGH. Stop on the first candidate while confirming, so the vehicle does not
back through the target. If the pose disappears during preparation, stop rather
than starting the next round. These reset settings and marker assumptions need
vehicle calibration; a timeout does not establish a heading or a starting pose.

The four route modules remain the source of each route's behaviour and default
test-pickup setting. `CompetitionMission` imports their controllers directly;
it does not carry another copied set of route or steering code. Future fixes to
the separate tests therefore feed the combined entry. Re-run the full mission
replay after each validated change. Programmatic callers can pass a detector or
four `test_pickup_bays` overrides to `CompetitionMission` / `run_competition`.

## Current physical route

Patterns below are **FL/FR/SL/SR**, in physical robot coordinates. White is 1;
black is 0. The front-right sensor is GP19, not a rear sensor.

1. Begin at `1111`, facing the ramp. After the existing gripper preparation,
   drive straight for `START_FORWARD_MS = 600` in `a_lower_test.py`, then pivot
   LEFT without another axle approach. Pivot timers start after the forward drive.
   Require an observed `0000`, then both front sensors HIGH for three consecutive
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
   Pivot RIGHT into A1L. Follow its line until both front sensors are LOW, after
   confirmed entry/front-pair evidence and consecutive end confirmations.
5. Use the validated adjacent-spur connector: reverse for 2,700 ms with front
   correction, pivot LEFT without a reverse-end front-pair gate, then advance
   for 1,200 ms after confirmed front-pair HIGH. Stop and pivot RIGHT in place
   until the front pair reacquires the line after the original turn guards.
   Both pivots ignore side interference. This enters A2L without returning to
   the main aisle. Later advances are 1,300/1,400/1,500/1,600 ms for A3L..A6L;
   no all-dark advance gate is used. No claw close is
   commanded at the first five empty test bays.
6. Enter A6L in the same way. After confirmed entry alignment, both fronts LOW
   for three samples define its end without an 800 ms on-line prerequisite.
   Stop, close the claw without an extra forward approach and keep the wheels
   stopped for the existing 3,000 ms wait.
   Then use the original 1,600 ms reverse and the mirrored front-only
   four-contact front-only return turn described above.
   Tilt up only after the turn is complete. These are commanded actions;
   no sensor establishes a secure grip.
7. Returning from A6L after the fourth front contact, drive forward, clear any
   side contacts from the turn, then detect both sides again and pivot LEFT onto
   the main aisle, heading south. Count
   LEFT branches A5L, A4L, A3L, A2L, A1L, Loading 1. Enter Loading 1 on branch 6
   with a LEFT pivot.
8. Preserve the current dropoff sequence: drive forward 600 ms, stop and tilt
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

1. After confirmed entry/front-pair evidence, qualify the end from consecutive
   both-front-LOW samples without requiring 800 ms on-line. Side lights do not veto it.
2. Use the original stopped pause, then reverse both wheels for **2,700 ms**
   (BL's B5L->B6L link uses **2,800 ms**)
   with reverse correction. Begin the first pivot without a reverse-end front gate.
3. Turn towards the next row, using the original pivot's departure, dark guard,
   minimum time and timeout. Ignore both side inputs. Require the live front
   pair HIGH for three consecutive samples; stop while confirming.
4. Drive forward for **1,200/1,300/1,400/1,500/1,600 ms** on links 1 through 5,
   regardless of the dark/side pattern. This bounded crossing uses straight commands;
   ordinary line-loss,
   corner detection and front steering do not take over the connector.
5. Stop and pivot in the opposite direction until both fronts are HIGH for
   three samples, ignoring side interference. This connector uses no axle approach and no
   extra timed turn after finding the line. Advance the bay index only after
   this feedback, then resume the existing front steering on the next spur.

| Rack / level | Direction entering the spur | First connector turn | Second connector turn |
| --- | --- | --- | --- |
| A lower | East | LEFT | RIGHT |
| B lower | West | RIGHT | LEFT |
| A upper | West | RIGHT | LEFT |
| B upper | East | LEFT | RIGHT |

These physical directions progress north through bays 1-6; A/B labels alone do
not determine the mirror because the upper bays are approached from the centre.
At the selected bay 6, close while stopped without the extra forward approach.
Wait three seconds, then reverse and complete the pickup turn: BL uses three
confirmed front contacts; AL, AU and BU use four.
Earlier selections keep the previous approach before the same close/return action.
Drive to the main aisle and
follow the existing delivery/home route. No magnetic sensor hardware is added.

Active route settings come from `a_lower_test.py`; the low-level core still has
its original fallback defaults for callers that do not pass a route policy.

| Parameter | Default |
| --- | --- |
| `AL_BAY_LINK_REVERSE_MS` | 2,700 ms of reverse motor output, after the existing pause |
| `BAY_LINK_REVERSE_DUTY` | Existing reverse duty, 0.50 |
| `AL_BAY_LINK_FORWARD_MS` | 1,200 ms initial straight gap crossing |
| `AL_BAY_LINK_FORWARD_STEP_MS` | 100 ms added per link |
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
| Servo settings in the support | Claw GP15, open 175 degrees (latest request on 24 November), closed 195 degrees; tilt GP13, down 15 degrees, carry 0 degrees. AL also sets `START_GRIPPER_OPEN_DEG = 175` in its console entry so serial execution uses the new angle even with an older cached support module. |
| Speed / timing settings in the support | Unchanged: main following 0.85, bay following 0.60, pivot 0.50, reverse 0.50; axle approach, steering ramps, bay extra turn and line-contact turnaround logic retained. |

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
| 2 | A1U through A6U, using the centre ramp | Loading 2 | Separate test implemented; A6U is the default test pickup. |
| 3 | B1L through B6L | Loading 3 | Separate test implemented; B6L is the default test pickup. |
| 4 | B1U through B6U, using the centre ramp | Loading 4 | Separate test implemented; B6U is the default test pickup. |

The complete mission still needs calibrated magnetic/presence detection,
physical grip/release evidence, physical ramp validation and physical acceptance of round transitions. This fixed
destination order is the team's current requested test plan. The course's
polarity-specific depot and indication rules remain separate; this route test
does not claim to implement or resolve them.

## Additional route sequences

The three new entries default to `TEST_PICKUP_BAY = 6`. Bays 1 through 5 are
visited without closing the claw; bay 6 closes while stopped, waits three seconds,
reverses, completes its configured pickup turnaround and tilts up (BL three
contacts, AU/BU four).
The optional detector interface can choose an earlier bay and stop further
searching; uncertain readings stop. Test selection is never called Hall evidence.

| Entry | Outbound and search | Return and dropoff |
| --- | --- | --- |
| `b_lower_test.py` | From ramp-facing `1111`, drive forward 600 ms, then pivot RIGHT through `0000` to confirmed front-pair HIGH. Ignore the departure crossing; at the right outer corner pivot LEFT north. Count LEFT branches: Loading 3, Loading 4, B1L. Enter B1L on branch 3, then use RIGHT/LEFT direct connectors and a final slow RIGHT trim to FL=1/FR=0 through B6L. | At B6L exit pivot RIGHT south. The first branch is already passed; count six new RIGHT branches and enter Loading 3 RIGHT. After release/reverse, pivot LEFT south; at the home corner pivot RIGHT west. Finish at stable `1101` after a new both-side crossing. |
| `a_upper_test.py` | Drive north from `1111`. Require sides clear, both sides HIGH at the box exit, then sides clear again before counting. The first fresh LEFT branch is A1U; both sides may be HIGH at this upper row. Enter LEFT, then use RIGHT/LEFT direct connectors through A6U. | At A6U exit turn RIGHT south. Count five upper rows, then the box upper edge; do not turn there. Clear it and observe the next both-side crossing at the start baseline. Turn RIGHT west, then RIGHT north at the left outer corner. Enter Loading 2 on its first RIGHT branch. Release/reverse, pivot RIGHT south, then LEFT east at the home corner. Finish at stable `1110` after a new both-side crossing. |
| `b_upper_test.py` | Same box/ramp departure. The first fresh RIGHT branch is B1U. Enter RIGHT, then use LEFT/RIGHT direct connectors through B6U. | At B6U exit turn LEFT south. Count five upper rows, then pass the box upper edge and turn LEFT east only at the next baseline crossing. At the right outer corner pivot LEFT north. Skip Loading 3; enter Loading 4 on the second LEFT branch. Release/reverse, pivot LEFT south, then RIGHT west at the home corner. Finish at stable `1101` after a new both-side crossing. |

If pickup is selected at bay k instead of bay 6, the descending upper-row count
is k-1; k=1 proceeds directly towards the box edge. B lower's return branch
base map count to Loading 3 is k+1; BL subtracts the one branch already passed
at re-entry, giving k new observed branches. Other profile counts are unchanged.

The upper startup sequence is **initial all HIGH -> side sensors LOW -> each
side's first HIGH (exit box, together or staggered) -> sides LOW -> ramp**.
The 24 November departure refinement latches left/right observations separately;
the same stable-clearance and row-count gates still apply. Return/finish marker
requirements remain unchanged.
On return the map implies the reverse marker order: the box upper edge first,
then the home baseline after a clear interval. These two crossings must remain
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
