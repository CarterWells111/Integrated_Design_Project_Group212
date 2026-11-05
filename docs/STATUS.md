# Working status

Updated: 5 November 2026.

## Objective

Prepare Software A's phase-1 framework and sensor/event-driven navigation for pull-request integration. The user explicitly wants code that adapts to the course's table variations without manual field dimensions.

The metric-profile startup dependency has been removed. Symbolic route steps are triggered by line/junction/arrival observations. Keep real sensor/actuator calibration and mechanical course limits, but do not require a coordinate survey or actual vehicle dimensions as software inputs. The approach targets the same known route topology with varying segment lengths/surfaces, not arbitrary unknown layouts.

## Scope and decisions

- MicroPython-oriented core with dependency-injected navigation, cargo, indicators and clock.
- Desktop simulation uses synthetic locations and readings; it is not a physical route or hardware driver.
- Course PicoBot platform confirmed from Moodle: Raspberry Pi Pico W / RP2040. Actual carrier revision, installed firmware, GPIO wiring and calibration remain unverified.
- School example code inspected for motor/actuator, servo, input/LED and VS Code/MicroPico configuration. Import-time demonstrations and blocking loops are documented in the constraints.
- No assumed GPIO values, firmware release, sensor thresholds or actuator timings.
- Changes are prepared on `codex/phase1-framework` for the requested PR and merge workflow. GitHub records the remote integration state. No firmware flash or board upload is part of this change.

## Completed software preparation

- Project instructions, interface/constraint documents and Software A's phase-1 checklist.
- EventNavigation implements the Navigation contract over a Motion sensor/steering adapter, with symbolic junction/marker steps and optional feedback UTURN.
- Junction/marker confirmation, clearing/rearming, unavailable/unexpected-branch faults, transient/persistent lost-line handling, turn/step timeouts and location invalidation after interrupted travel.
- Pre-merge review tightened rearming: uncertain lost-line samples cannot clear a junction, marker departure must be stable, prior marker-clearance evidence survives turns, and intermediate checkpoints reset junction counting.
- Separate course-limit constants retained as mechanical requirements; metric profile/template/checker and mandatory survey gate removed.
- Synthetic navigation demonstration varies event spacing; integration tests connect EventNavigation to A's two-delivery/return mission.
- Cooperative mission lifecycle with separate navigation/cargo/indicator adapters, explicit targets and level-aware depot mappings.
- Bounded inspection retries, stop priority/latching, action/run timeouts and best-effort independent subsystem shutdown.
- Synthetic desktop scenarios and an explicitly run runtime-inspection script that does not configure outputs.
- Optional VS Code extension recommendations from the course examples; nothing installed automatically.
- Focused desktop tests for normal, empty/unknown, stop, timeout, tick wraparound, adapter failure and control-loop shutdown.

## Remaining hardware work

- Confirm the actual carrier, firmware, needed course libraries, pinout and electrical interfaces.
- Confirm the symbolic routes, arrival directions and physical observations available for branches, turn completion and station alignment.
- Implement and calibrate the real Motion adapter: sensing, line-following control, turn/reacquisition and stopping. Validate on different available tables and loads.
- Verify magnetic readings, grabber/indicator operation and start/stop on the supplied hardware.
- Have Software B review the event-navigation contract and connect the real sensor/steering adapter.
- Complete the remaining physical checklist in `PHASE1.md`; the overall first phase is not yet physically accepted.

## Verification

- CPython 3.12: `python -m unittest discover -s tests -v` - 48 tests passed after pre-merge fixes. Coverage includes variable event spacing, junction/marker rearming, branch/lost-line/turn faults, canceled location, separate turn timing and integration with the two-delivery/return mission. All fixtures use synthetic data.
- Focused pre-merge review reproduced and verified four rearming/arrival edge cases; no Important/Critical findings remain for the phase-1 framework scope.
- CPython compilation check for core modules, drivers, tools and tests - passed. This is not a MicroPython firmware-compatibility test.
- Desktop scenarios normal/empty/unknown/stop/timeout - all matched their expected state, delivery count and exit code. Timeout intentionally exits 1.
- Final `tools.simulate_navigation` run: both short and long synthetic segments reached ARRIVED with the same LEFT instruction. Final mission simulation also completed two synthetic deliveries and return.
- Seven Markdown documents parsed; local links, code fences, JSON and source whitespace checked.
- Obsolete metric-profile files, mandatory survey references and the metric startup wrapper are removed. No actual dimensions are required by the navigation API.
- Actual MicroPython execution, firmware inspection, GPIO, sensing, steering, station recognition, actuation and physical start/stop are not tested. Synthetic observations are not proof of physical adaptability.

## Next session

1. Read this file, `PHASE1.md` and `INTERFACES.md` before editing.
2. Read `ADAPTIVE_NAVIGATION.md`; A/B agree the symbolic route sequence and physically observable junction/arrival events. No manual length/coordinate survey is required.
3. Connect the PicoBot using the course procedure and explicitly run `tools/probe_runtime.py` on the board; confirm actual wiring and available sensing.
4. B implements Motion; A implements cargo/indicators and integrates. Validate sensing/steering/alignment and stop response using the real robot; keep source demonstrations separate.
