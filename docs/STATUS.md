# Software progress

Updated 11 November 2026.

The full delivery mission and the separate 16 November line-test program run in desktop simulation. Both use the shared runtime and motion components. Board configuration, calibration and physical acceptance are pending.

| Area | Implemented and exercised on desktop | Pending on the vehicle |
| --- | --- | --- |
| 16 November line test | Standalone start box → B3L → Loading 4 → start box route. Junction checks, feedback turns, stopped pickup and unload pauses, and full-box parking checks. Separate board entry and 13-file upload package. | Confirm wiring and observable route feedback. Calibrate and repeat the complete untethered run on the team's chassis. |
| Delivery mission | Visits configured pickups, skips empty bays, chooses polarity-specific depots and returns home. Bounded retries, timeouts, and latched stop and fault states. | Confirm the directed route and station map, start and stop wiring, button debounce and stop latency. |
| Cargo identification | Uses calibrated Hall readings with presence evidence to distinguish north, south, empty and uncertain readings. | Collect sensor samples and verify presence detection for the installed geometry. |
| Pickup and unloading | Runs configured grabber steps. Requires target feedback and fresh evidence of a secure grip or release. Increments the delivery count after a verified release. | Select the mechanism, define safe holding and actuator limits, and verify position and cargo feedback. |
| Payload loss protection | Checks holding before each loaded navigation update and again before unloading. Loss or unavailable evidence stops the mission. The affected item is excluded from the count and completed deliveries retain their count. | Verify that live grip feedback distinguishes secured, absent and uncertain states during travel and at the depot. |
| Motion and navigation | Follows the line, checks junction patterns, handles brief line loss and turns using exit feedback. Uses symbolic routes without a metric map. Selects load and terrain speed profiles and stops on a blocked-path report. | Calibrate line channels, wheel direction and feedback. Validate ramp detection or route events, the obstacle input, loaded turns and recovery on available tables. |
| Station alignment and parking | Slows at aligned station candidates, commands zero, and confirms standstill. Home arrival requires evidence of full box entry. | Confirm station evidence at empty bays, reliable standstill and full vehicle entry into the start box. |
| Indicators | Red for north and green for south, with mutually exclusive outputs and configurable amber behaviour. | Verify isolated outputs and confirm the amber policy for the start area. |
| Optional traffic-light scoring | Pending. | Confirm the course IR receiver and signal before implementing or testing it. |

## Hardware evidence (bench, 11 November 2026)

- Controller REPL reports `MicroPython v1.29.0 on 2026-08-24; Raspberry Pi Pico2 with RP2350` (build `RPI_PICO2`). PicoBot - Getting Started also states RP2350 (Pico 2). This supersedes the earlier Pico W / RP2040 assumption; the installed build is not the Wi-Fi variant.
- Drive motors: motor 3 (DIR GP4, PWM GP5) is the **right** wheel; motor 4 (DIR GP7, PWM GP6) is the **left** wheel. Each motor ran forward and reverse on its own and both ran together.
- The motors are mirrored. Vehicle forward = motor 3 `Forward()` + motor 4 `Reverse()`, i.e. `right_forward_sign = +1`, `left_forward_sign = -1` (with `Forward()` = DIR 0). Confirmed with `hardware_tests/test_motor.py::test_drive_straight()`: the vehicle drove forward, then backward.
- Not yet measured: straight-line drift between the two motors, speed at a given duty, stopping distance.

## Verification

- The current code passed 191 desktop tests. Six departure regressions cover starting before, on and past the box T, repeated-junction rejection, valid optional declarations, compiled route validation, timeout and stop behaviour. All six line-test scenarios reached their expected states with both wheel commands at zero at termination. The full mission simulation completed two deliveries and returned.
- The 13 staged line-test files match the upload allowlist. The board entry reports that hardware is disabled when the verified configuration module is absent.
- The previous integration run passed 12 motion scenarios and nine mission integration checks. The payload loss regressions cover loss and unavailable feedback in transit, plus loss at the second depot before unloading. The last case preserves the first completed delivery.
- Installed MicroPython, wiring, sensor and actuator behaviour, and untethered vehicle runs remain unverified.

## Next checks

1. Controller, firmware and drive-motor pins are confirmed (see Hardware evidence). Confirm the remaining pins, isolation and feedback signals with the [hardware bring-up checklist](PHASE1.md).
2. Calibrate steering and verify stop, branch recognition, alignment and full-box parking. Use the [16 November route and upload guide](../line_test_1116/README.md) for the first untethered run.
3. Verify the grabber, presence and polarity sensing, live grip and indicators. Run the full delivery mission through two deliveries and return, then record the revision, calibration and results.
