# Working status

Updated: 5 November 2026.

## Objective and scope

Implement Software A's cargo recognition, grab/drop control and indicators after the phase-1 framework was merged. Local development and testing are complete; the user now requests a pull request and safe merge after review. No board upload or firmware change is included. GitHub records the remote integration state.

Navigation still uses sensor events and symbolic routes without mandatory field dimensions or actual vehicle-size inputs. It targets the known course topology with varying segment lengths/surfaces. Course mechanical limits and actual sensor/actuator calibration remain necessary.

## Current decisions

- A owns mission/cargo/indicators; B owns real Motion, line following, route execution, alignment and parking.
- PicoBot / Pico W / RP2040 platform was confirmed from Moodle. Actual carrier, firmware, pin map and electrical interfaces remain unverified.
- User confirmed the grabber mechanism is not yet decided. No servo angles, actuator travel, polarity, GPIO or movement timings are guessed.
- Portable control logic accepts explicit calibration, action sequences and non-blocking feedback ports. Synthetic examples are not robot configuration.
- N/S classification requires calibrated Hall data and valid presence evidence; neutral/uncertain field does not establish EMPTY.
- Successful grab/drop requires target feedback plus fresh secured/released evidence. Missing feedback times out; elapsed time never creates success.
- Stop/fault latches and requests mechanically safe holding, without automatically opening. Interrupted cargo state is unknown.
- Amber policy remains unresolved by the course wording. The controller requires explicit choices; demo OFF/BLINK/OFF is synthetic only.

## Completed software

- Existing mission, level-aware destinations, bounded retries/timeouts, independent subsystem shutdown and default hardware-disabled entry point.
- Existing EventNavigation with confirmed junction/marker events, feedback turns, bounded lost-line handling and two-delivery integration.
- `cargo.py`: calibrated N/S bands, consecutive recognition, action steps, package verification, state/age guards and feedback-driven grab/drop controller.
- New Cargo `begin_inspection()` lifecycle call from Mission resets previous-bay evidence; SimulatedCargo and interface documents updated. B's navigation API is unchanged.
- `indicators.py`: mutually exclusive steady N/S colors, non-blocking amber timing, explicit policy, latched stop and failed-write retries.
- `drivers/ports.py`: opt-in wrappers around caller-created ADC/digital inputs and isolated LED outputs; no pin allocation or constructor I/O.
- `tools/simulate_cargo.py`: full mission with synthetic low-level samples/feedback and normal, empty, noise, unknown, stop, stalled, no-feedback and failed-release scenarios.
- Chinese setup/testing guide `A_SUBSYSTEMS.md`; README and phase-1 checklist updated without marking physical checks complete.

## Verification

- CPython 3.12: `python -m unittest discover -s tests -v` passed all 114 tests, including all 48 previous framework tests and 66 added cargo/indicator/port/integration checks.
- New checks cover noisy/unknown/empty readings, calibration rejection, cross-bay evidence, stale PICK permission, step/verification timeouts, feedback exceptions, stop during every manipulation phase, tick wrap and LED polarity/switching failures.
- Existing mission demo and new cargo demo both completed two synthetic deliveries and return.
- All eight new cargo CLI scenarios matched expected state, delivery count and exit code: normal/noise DONE with two deliveries, empty/unknown DONE with one, stop STOPPED with zero, stalled/no-feedback/failed-release FAULT with zero and exit 1.
- All 23 Python sources compiled on CPython; source whitespace, Markdown fences/local links, VS Code JSON and `git diff --check` passed. Compilation is not a MicroPython runtime test.
- Focused review identified auxiliary sensor cleanup before actuator stop; stop now attempts actuator holding directly. A regression check confirms sensor-reset failure cannot suppress this attempt.
- Independent pre-PR review passed with no remaining correctness findings; reviewer separately ran all 114 desktop tests and normal/failure demonstrations. The current remote baseline has no CI workflow; remote diff/head/check status must be checked before merging.
- Actual MicroPython runtime, wiring, sensing, actuation, held-cargo feedback, LEDs and physical start/stop have not been tested. Desktop simulation is not physical acceptance.

## Next steps requiring hardware decisions

1. Agree the mechanism, action targets, safe stop/holding behavior and observable secured/released feedback with mechanics/electronics.
2. Check firmware, pins, isolation and initial output levels; implement the real actuator port and validated presence/held-cargo inputs.
3. Measure Hall bands and sensor behavior in the installed arrangement, then configure real action/verification guards. Do not copy demo values.
4. Clarify amber start-area behavior; select the actual policy.
5. B connects real sensing/steering and physically justified ARRIVED/alignment; jointly test pickup, loaded travel, drop, stop and return across available tables. No metric map gate is required.

All physical acceptance boxes remain pending in `PHASE1.md`. The source is prepared for the requested pull-request integration; this does not enable a real hardware backend or establish physical acceptance.
