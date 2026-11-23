# Competition route development

Local baseline: remote main `ed9ef20`, fetched on 23 November 2026. Four separate
route test entries and the combined `first_competition.py` entry are available.
The combined entry chains Loading 1, 2, 3 and 4 with sensor-confirmed home resets.
The new Competition entries have not been uploaded to the Pico or verified on
the vehicle as part of this change. Publishing the code does not establish
physical acceptance.

## Files and upload selection

| File | Role |
| --- | --- |
| `a_lower_test.py` | **Run this file** for the new A1L through A6L test. Console `start` begins one run. |
| `a_upper_test.py` | Run A1U through A6U, descend to the start baseline, then Loading 2 and home. |
| `b_lower_test.py` | Run B1L through B6L, then Loading 3 and home. |
| `b_upper_test.py` | Run B1U through B6U, descend to the start baseline, then Loading 4 and home. |
| `route_common.py` | Shared sequencer and board entry for the three additional tests and the combined entry. Imports the A-lower helpers without running that route. |
| `field_map.py` | Reusable symbolic topology: all 24 rack locations, four loading areas, three aisles, ramp, box edge and home. Also records the planned round order. No physical dimensions are required. |
| `first_competition.py` | **Full four-round entry** and the shared action library, renamed from the Competition copy of `slow_line_drive_gripper.py`. The original action/steering/servo/motor definitions remain unchanged; the board entry now runs the combined mission. The original file outside Competition is untouched. |

For A lower, copy `a_lower_test.py`, `field_map.py` and
`first_competition.py` together to the Pico root. For any additional route,
also copy `route_common.py` and the chosen test entry. Alternatively, copy all
seven Python files from this folder to the Pico root and run exactly one of the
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

1. Begin at `1111`, facing the ramp. Pivot LEFT, without an axle approach.
   Require an observed `0000`, then `1101` for three consecutive samples before
   driving west. The original pivot minimum, pause and timeout still apply.
2. Ignore the first both-side HIGH crossing after this alignment. It must clear
   before the first corner can be detected. Front steering stays active. The
   original three-second side-turn guard starts when forward departure begins.
3. At the first corner, both front sensors must be LOW and only the right side
   HIGH for five samples. Pivot RIGHT onto the left lower aisle, heading north.
4. Count stable RIGHT branches: Loading 2 is 1, Loading 1 is 2, A1L is 3.
   Pivot RIGHT into A1L. Follow its line to the all-dark end, after the original
   minimum time spent on the spur line. Back up and execute the mirrored
   original 180-degree turn. Drive west back to the main aisle.
5. Confirm both side sensors at the main aisle, including the original paired
   observation window. Pivot RIGHT, heading north. Count the next new RIGHT
   branch and enter A2L. Repeat for A3L, A4L and A5L. Do not close the claw at
   these empty test bays.
6. Enter A6L in the same way. At its confirmed end, use the original 300 ms
   extra approach, close the claw and keep the wheels stopped for 3,000 ms.
   Then use the original 1,600 ms reverse and mirrored 180-degree turn.
   Tilt up only after the turn is complete. These are commanded actions;
   no sensor establishes a secure grip.
7. Returning from A6L, pivot LEFT onto the main aisle, heading south. Count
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

## Configuration and retained actions

| Setting / interface | Current value and meaning |
| --- | --- |
| `TEST_PICKUP_BAY` in `a_lower_test.py` | `6`, explicitly requested for this test. It is a test choice, not magnetic detection. `None` visits all bays without closing or releasing. |
| Optional `detector(bay_name)` | Supply to `CompetitionController` / `run_route` later. `True` selects a magnetic box; `False` continues searching; uncertain or invalid results stop. A selected bay skips later bays and returns to Loading 1 using a map-derived branch count. No Hall GPIO or thresholds are configured yet. |
| `LEG_TIMEOUT_MS` in the entry | 60,000 ms per following stage, provisional. An absent expected event stops; elapsed time never establishes arrival. Original manoeuvre timeouts still bound each action. |
| `SENSOR_GPIOS` in the preserved support | FL20, FR19, SL21, SR18. |
| Drive mapping in the support | Left DIR7/PWM6 with powered forward sign `+1`; right DIR4/PWM5 with forward sign `+1`, as in the latest vehicle-tuned entry. No polarity changes. |
| Servo settings in the support | Claw GP15, open 170 degrees, closed 195 degrees; tilt GP13, down 15 degrees, carry 0 degrees. These are the latest refitted-arm settings from main, rather than the superseded 260/270 settings. |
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
visited without closing the claw; bay 6 uses the existing extra approach,
three-second close wait, reverse, line-contact turnaround and tilt-up actions.
The optional detector interface can choose an earlier bay and stop further
searching; uncertain readings stop. Test selection is never called Hall evidence.

| Entry | Outbound and search | Return and dropoff |
| --- | --- | --- |
| `b_lower_test.py` | From ramp-facing `1111`, pivot RIGHT through `0000` to stable `1110`. Ignore the departure crossing; at the right outer corner pivot LEFT north. Count LEFT branches: Loading 3, Loading 4, B1L. Enter B1L on branch 3, then each next bay on the next LEFT branch. At each bay exit, LEFT continues north. | At B6L exit pivot RIGHT south. Count seven RIGHT branches: B5L through B1L, Loading 4, Loading 3. Enter Loading 3 RIGHT. After release/reverse, pivot LEFT south; at the home corner pivot RIGHT west. Finish at stable `1101` after a new both-side crossing. |
| `a_upper_test.py` | Drive north from `1111`. Require sides clear, both sides HIGH at the box exit, then sides clear again before counting. The first fresh LEFT branch is A1U; both side sensors may be HIGH because each upper row also has a B branch. Enter LEFT, turn around, and exit LEFT to continue north through A6U. | At A6U exit turn RIGHT south. Count five upper rows, then the box upper edge; do not turn there. Clear it and observe the next both-side crossing at the start baseline. Turn RIGHT west, then RIGHT north at the left outer corner. Enter Loading 2 on its first RIGHT branch. Release/reverse, pivot RIGHT south, then LEFT east at the home corner. Finish at stable `1110` after a new both-side crossing. |
| `b_upper_test.py` | Same box/ramp departure. The first fresh RIGHT branch is B1U. Enter RIGHT and exit RIGHT to continue north through B6U. Bilateral upper rows count once. | At B6U exit turn LEFT south. Count five upper rows, then pass the box upper edge and turn LEFT east only at the next baseline crossing. At the right outer corner pivot LEFT north. Skip Loading 3; enter Loading 4 on the second LEFT branch. Release/reverse, pivot LEFT south, then RIGHT west at the home corner. Finish at stable `1101` after a new both-side crossing. |

If pickup is selected at bay k instead of bay 6, the descending upper-row count
is k-1; k=1 proceeds directly towards the box edge. B lower's return branch
count to Loading 3 is k+1. These counts come from the current symbolic topology.

The upper startup sequence, confirmed by the user on 23 November, is **initial
all HIGH -> side sensors LOW -> both sides HIGH (exit box) -> sides LOW -> ramp**.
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

- [ ] `1111 -> 0000 -> 1101` reaches the intended initial heading and the next
  both-side crossing is ignored.
- [ ] Physical RIGHT pivots head north, then into A1L on the third branch.
- [ ] Each A-side reverse/180 turn reacquires its own spur, and its main-line
  exit cannot be mistaken for an adjacent bay line.
- [ ] The next branch is counted once after each exit; all six bay labels match.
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
