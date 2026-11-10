# Working status

Updated: 10 November 2026.

## Objective and scope

Implement and test Software B's motion, route and parking logic against the existing A mission, cargo and indicators. B is prepared for pull request review. The desktop integration uses synthetic raw readings and wheel outputs.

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
- B uses calibrated per-channel line readings, configured track/junction patterns, proportional wheel correction and four load/terrain speed profiles. The actual sensor layout, route events and motor settings remain to be established on the chassis.
- An aligned station is a candidate. LineMotion requires a full-parking observation for the home marker. Navigation sends zero and confirms stationary samples before arrival. Turns require feedback for the requested exit and also confirm stationary samples after zero.

## Completed software

- Existing mission, level-aware destinations, bounded retries/timeouts, independent subsystem shutdown and default hardware-disabled entry point.
- Existing EventNavigation with confirmed junction/marker events, feedback turns, bounded lost-line handling and two-delivery integration.
- `cargo.py`: calibrated N/S bands, consecutive recognition, action steps, package verification, state/age guards and feedback-driven grab/drop controller.
- New Cargo `begin_inspection()` lifecycle call from Mission resets previous-bay evidence; SimulatedCargo and interface documents updated. B's navigation API is unchanged.
- `indicators.py`: mutually exclusive steady N/S colors, non-blocking amber timing, explicit policy, latched stop and failed-write retries.
- `drivers/ports.py`: opt-in wrappers around caller-created ADC/digital inputs and isolated LED outputs; no pin allocation or constructor I/O.
- `tools/simulate_cargo.py`: full mission with synthetic low-level samples/feedback and normal, empty, noise, unknown, stop, stalled, no-feedback and failed-release scenarios.
- Chinese setup/testing guide `A_SUBSYSTEMS.md`; README and phase-1 checklist updated without marking physical checks complete.
- `motion.py` and `drivers/motion_ports.py`: raw line normalization, bounded steering, pattern-based branch detection, feedback turns, station approach limits, parking qualification, ADC sampling and independent wheel shutdown.
- `routes.py`: preflight coverage for reachable pickup, both polarity destinations, skips and return. Explicit directed legs may be joined at observed pose checkpoints.
- `tools/simulate_motion.py` and `B_SUBSYSTEMS.md`: A/B integration through `main.run()`, phase-by-phase status, configuration and physical acceptance steps.

## Verification

- CPython 3.12: `python -m unittest discover -s tests -v` passed all 161 tests, including the 114 previous tests and 47 added motion, route, port and integration checks.
- New checks cover noisy/unknown/empty readings, calibration rejection, cross-bay evidence, stale PICK permission, step/verification timeouts, feedback exceptions, stop during every manipulation phase, tick wrap and LED polarity/switching failures.
- Existing mission demo and new cargo demo both completed two synthetic deliveries and return.
- All eight new cargo CLI scenarios matched expected state, delivery count and exit code: normal/noise DONE with two deliveries, empty/unknown DONE with one, stop STOPPED with zero, stalled/no-feedback/failed-release FAULT with zero and exit 1.
- The original mission, event navigation and cargo demos still pass. The integrated motion demo returns after two deliveries across five synthetic segment lengths, handles empty bays and briefly lost lines, and uses the loaded ramp profile during a turn.
- All nine motion CLI scenarios matched expected states, delivery counts and exit codes. Persistent line loss, absent turn feedback, an obstacle and unconfirmed parking each fault with both wheels at zero. The stop request latches during a pivot. The run guard faults at 300000 ms on the simulated clock.
- Feedback-order checks verify that turn and marker completion count stationary samples after the initial zero command.
- Premerge review reproduced stationary junction-pattern dropout and a mismatch between the return marker and the parking marker. Regression checks cover movement evidence on STRAIGHT and parking marker validation at setup and route start.
- Actual MicroPython runtime, wiring, sensing, actuation, held-cargo feedback, LEDs and physical start/stop have not been tested. Desktop simulation is not physical acceptance.

## Next steps requiring hardware decisions

1. Agree the mechanism, action targets, safe stop/holding behavior and observable secured/released feedback with mechanics/electronics.
2. Check firmware, pins, isolation and initial output levels; implement the real actuator port and validated presence/held-cargo inputs.
3. Measure Hall bands and sensor behavior in the installed arrangement, then configure real action/verification guards. Do not copy demo values.
4. Clarify amber start-area behavior; select the actual policy.
5. B and electronics confirm ADC channels, motor signs, calibrated line/junction patterns, stationary feedback and observable turn/arrival/parking criteria. B and A fill in the verified directed pose route table, then test practice and own chassis, loaded turns and ramps, stop, deliveries and return across available tables.

Physical acceptance remains pending in `PHASE1.md`. The real route table and bench-to-vehicle test sequence are tracked in `B_SUBSYSTEMS.md`.
