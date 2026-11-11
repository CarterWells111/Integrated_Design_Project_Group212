# Working status

Updated: 11 November 2026.

## Objective and scope

This status tracks the integrated A/B software, including the payload loss guard for transport and unloading. Desktop integration uses synthetic sensor readings and wheel outputs. Physical robot validation is pending.

Navigation still uses sensor events and symbolic routes without mandatory field dimensions or actual vehicle-size inputs. It targets the known course topology with varying segment lengths/surfaces. Course mechanical limits and actual sensor/actuator calibration remain necessary.

## Current decisions

- A owns mission/cargo/indicators; B owns real Motion, line following, route execution, alignment and parking.
- PicoBot / Pico 2 / RP2350 with MicroPython v1.29.0 confirmed on the bench (see Hardware evidence). Pin map and electrical interfaces beyond the drive motors remain unverified.
- User confirmed the grabber mechanism is not yet decided. No servo angles, actuator travel, polarity, GPIO or movement timings are guessed.
- Portable control logic accepts explicit calibration, action sequences and non-blocking feedback ports. Synthetic examples are not robot configuration.
- N/S classification requires calibrated Hall data and valid presence evidence; neutral/uncertain field does not establish EMPTY.
- Successful grab/drop requires target feedback plus fresh secured/released evidence. Missing feedback times out; elapsed time never creates success.
- Transport checks live holding evidence before each navigation update. Unloading checks it again at the depot before actuator movement. Confirmed loss and unavailable evidence stop the mission, with separate diagnostics and no count for the affected item.
- Stop/fault latches and requests mechanically safe holding, without automatically opening. Interrupted cargo state is unknown.
- Amber policy remains unresolved by the course wording. The controller requires explicit choices; demo OFF/BLINK/OFF is synthetic only.
- B uses calibrated per-channel line readings, configured track/junction patterns, proportional wheel correction and four load/terrain speed profiles. The actual sensor layout, route events and motor settings remain to be established on the chassis.
- An aligned station is a candidate. LineMotion requires a full-parking observation for the home marker. Navigation sends zero and confirms stationary samples before arrival. Turns require feedback for the requested exit and also confirm stationary samples after zero.

## Hardware evidence (bench, 11 November 2026)

- Controller REPL reports `MicroPython v1.29.0 on 2026-08-24; Raspberry Pi Pico2 with RP2350` (build `RPI_PICO2`). PicoBot - Getting Started also states RP2350 (Pico 2). This supersedes the earlier Pico W / RP2040 assumption; the installed build is not the Wi-Fi variant.
- Drive motors: motor 3 (DIR GP4, PWM GP5) is the **right** wheel; motor 4 (DIR GP7, PWM GP6) is the **left** wheel. Each motor ran forward and reverse on its own and both ran together.
- The motors are mirrored. Vehicle forward = motor 3 `Forward()` + motor 4 `Reverse()`, i.e. `right_forward_sign = +1`, `left_forward_sign = -1` (with `Forward()` = DIR 0). Confirmed with `hardware_tests/test_motor.py::test_drive_straight()`: the vehicle drove forward, then backward.
- Not yet measured: straight-line drift between the two motors, speed at a given duty, stopping distance.

## Software and hardware progress

| Function | Software implemented | Hardware or feedback required |
| --- | --- | --- |
| A · Mission control | Selects pickups and polarity-specific depots, skips empty bays, returns to the start, and handles stop requests and timeouts. | Start and stop buttons, input wiring, and a verified route and station map. |
| A · Cargo identification | Classifies north and south polarity from calibrated Hall readings and distinguishes an empty bay from an uncertain reading. | Hall sensor, real calibration samples, and reliable evidence of whether a package is present. |
| A · Pickup and unloading | Runs the grabber in steps, verifies the grip before departure, and counts a delivery after release is confirmed. | Grabber and actuator driver, actuator position feedback, and evidence that the package is held or released. |
| A · Payload loss protection | Reads the grip before each loaded navigation update and again before unloading. Confirmed loss or unavailable feedback stops the mission. Earlier deliveries retain their count. | Live grip feedback that reliably distinguishes a held package, an empty gripper, and an uncertain reading while the robot is moving. |
| A · Indicator lights | Shows red for north and green for south. Amber light behaviour is configurable. | Red, green and amber LEDs with isolated outputs. Confirm amber behaviour in the start area. |
| B · Line following and turns | Corrects steering, detects configured junctions, handles line loss, and uses feedback to complete crossings, turns and U-turns. | Calibrated line sensors, two driven wheels, correct exit evidence, and motion and standstill feedback. |
| B · Station alignment and parking | Slows near stations, checks alignment and standstill before handing over to A, and requires the whole robot to be inside the start box before finishing. | Station signals that work at empty bays, plus alignment, standstill and full parking evidence. |
| B · Load, ramps and obstacles | Selects one of four speed profiles based on load and terrain. Stops when the path is reported blocked. | Load status from A, ramp detection or a verified route event, and obstacle detection for the blocked-path signal. |
| Optional · Traffic light scoring | Pending. | An IR receiver compatible with the course traffic light signal. |

## Verification

- CPython 3.12: `python -m unittest discover -s tests -v` passed all 164 tests, including the 161 prior tests and three added payload monitoring and unloading regressions.
- New checks cover noisy/unknown/empty readings, calibration rejection, cross-bay evidence, stale PICK permission, step/verification timeouts, feedback exceptions, stop during every manipulation phase, tick wrap and LED polarity/switching failures.
- Existing mission demo and new cargo demo both completed two synthetic deliveries and return.
- All eight new cargo CLI scenarios matched expected state, delivery count and exit code: normal/noise DONE with two deliveries, empty/unknown DONE with one, stop STOPPED with zero, stalled/no-feedback/failed-release FAULT with zero and exit 1.
- The original mission, event navigation and cargo demos still pass. The integrated motion demo returns after two deliveries across five synthetic segment lengths, handles empty bays and briefly lost lines, and uses the loaded ramp profile during a turn.
- All 12 motion CLI scenarios matched expected states, delivery counts, exit codes and zero final wheel commands. The prior nine A/B handoff checks passed again.
- Confirmed payload loss or unavailable feedback in transit faults before another drive command or unload and leaves the count at zero. Loss after the second arrival suppresses its unload and preserves the first delivery count. All three cases reproduced false success against the prior core.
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
