# Software progress

Updated 12 November 2026.

The full delivery mission and the separate 16 November line-test program run in desktop simulation. The line-test configuration now incorporates the controller and drive evidence from PR #6. Four-channel wiring, calibration and physical acceptance are pending.

| Area | Implemented and exercised on desktop | Pending on the vehicle |
| --- | --- | --- |
| 16 November line test | Standalone start box → B3L → Loading 4 → start box route. Four-channel steering, configurable side junction counts, bounded forward and reverse probing, and stopped alignment before each side turn. Front and rear sensors confirm line reacquisition. Separate board entry and 14-file upload package. | Confirm the channel assignments and electrical interface. Measure line thresholds and junction patterns. Tune probe power and travel limits to stay within one junction. Verify turn, standstill, station and parking feedback on the chassis. |
| Delivery mission | Visits configured pickups, skips empty bays, chooses polarity-specific depots and returns home. Bounded retries, timeouts, and latched stop and fault states. | Confirm the directed route and station map, start and stop wiring, button debounce and stop latency. |
| Cargo identification | Uses calibrated Hall readings with presence evidence to distinguish north, south, empty and uncertain readings. | Collect sensor samples and verify presence detection for the installed geometry. |
| Pickup and unloading | Runs configured grabber steps. Requires target feedback and fresh evidence of a secure grip or release. Increments the delivery count after a verified release. | Select the mechanism, define safe holding and actuator limits, and verify position and cargo feedback. |
| Payload loss protection | Checks holding before each loaded navigation update and again before unloading. Loss or unavailable evidence stops the mission. The affected item is excluded from the count and completed deliveries retain their count. | Verify that live grip feedback distinguishes secured, absent and uncertain states during travel and at the depot. |
| Motion and navigation | Follows the line, checks junction patterns, handles brief line loss and turns using exit feedback. Uses symbolic routes without a metric map. Selects load and terrain speed profiles and stops on a blocked-path report. The line-test template includes the bench-confirmed drive mapping. | Calibrate line channels and drive response. Validate ramp detection or route events, the obstacle input, loaded turns and recovery on available tables. |
| Station alignment and parking | Slows at aligned station candidates, commands zero, and confirms standstill. Home arrival requires evidence of full box entry. | Confirm station evidence at empty bays, reliable standstill and full vehicle entry into the start box. |
| Indicators | Red for north and green for south, with mutually exclusive outputs and configurable amber behaviour. | Verify isolated outputs and confirm the amber policy for the start area. |
| Optional traffic-light scoring | Pending. | Confirm the course IR receiver and signal before implementing or testing it. |

## Hardware evidence (bench, 11 November 2026)

- Controller REPL reports `MicroPython v1.29.0 on 2026-08-24; Raspberry Pi Pico2 with RP2350` (build `RPI_PICO2`). PicoBot - Getting Started also identifies the RP2350 platform.
- Motor 3 drives the right wheel on DIR GP4 and PWM GP5. Motor 4 drives the left wheel on DIR GP7 and PWM GP6. Both wheels ran forward and reverse individually and together.
- The wheels are mirrored. Vehicle forward uses motor 3 `Forward()` and motor 4 `Reverse()`, which gives `right_forward_sign = +1` and `left_forward_sign = -1` with `Forward()` at DIR 0. `hardware_tests/test_motor.py::test_drive_straight()` confirmed forward and backward motion using 1000 Hz PWM. Straight-line drift, speed versus duty and stopping distance remain to be measured.
- The line-test [hardware template](../line_test_1116/line_test_hardware.example.py) reuses the drive mapping. `DigitalMotionInputs` accepts four verified `Pin.value()` inputs in front, rear, left and right order. `hardware_tests/test_input.py` shows the single-sensor GP18 example and the datasheet's white-high and black-low convention. The actual four-channel assignments and measured line patterns remain open.
- Start/stop button: the fitted part is a bare two-terminal panel-mount push button with no indicator LED or module board. This differs from the push-button module in PicoBot - Getting Started (page 8: 22 x 30 mm board, on-board indicator LED, 3.3-5 V supply, digital output). `hardware_tests/test_button.py` wires one terminal to GP22 (header pin 29) and the other to GND (header pin 28), using the internal pull-up, so the pin reads 1 when released and 0 when pressed. The button moved from GP20 to GP22 on 16 November because GP20 is now the front-left line sensor. The pull-up is used because RP2350 erratum E9 affects only the internal pull-down. Bench result on 11 November, taken on GP20 with unsoldered jumper connections: `test_button_raw()` read 1 released and 0 pressed. `test_button_count()` counted 9 of 14 presses with 43 raw falling edges, and single presses showed up to 10 edges. The 30 ms trailing-edge debounce therefore misses presses on this wiring. The terminals will be soldered and the count retested before a debounce method is chosen.

## Verification

- The standalone unloading sequence was confirmed on the vehicle before the latest exit changes. Both powered route modes approach the second right-side branch for 0.5 seconds, pause, and pivot. At the unloading right turn they hold on a valid front pair after the 1.8-second minimum and drive forward once both readings are stable. Replays verify matching wheel commands and correct side-sensor steering from the second-branch marker to the finish.
- The fifth-branch pickup turn pivots on the stationary left wheel for at least two seconds. The pickup U-turn pivots at 38 percent per wheel, requires a complete left-sensor sweep before checking the front pair, and holds on the pair for five readings after the two-second minimum. The minimum is an estimate, since the controller has no angle feedback. If the pickup turn cannot confirm its sweep and alignment within five seconds, it stops. Replays cover premature front readings, sensor chatter, and a missing or stuck left-sensor reading. The latest pickup behavior still needs a vehicle run.

- The current desktop suite passes 213 tests. Both powered bundles pass the route replay, and all four generated Pico scripts compile with MicroPython 1.29. The desktop delivery simulation completes two deliveries and returns home.

- The powered Pico scripts cover the full route and a separate unloading and return replay. Both use two front sensors and two side sensors. They confirm the second right-side line, align to the unloading lane, switch to side-sensor steering on the wide white area and stop at the ordered finish markers. The current unloading U-turn duty is 36.45 percent per wheel in opposite directions. Final route, stopping position and wheel response still need a full vehicle run.

- The separate hand-push check reads four digital GPIOs and prints the signed wheel commands from the line-test controller. The local suite passed 209 desktop tests, including a hand-push replay of steering, reversing, pivoting and stopping. The standalone manual_push.py bundle passed the same controller replay. Live sensor readings remain to be checked on the chassis.
- The current code passed 208 desktop tests, including digital input ordering and bench-mapped PWM/DIR commands with fake hardware. All 12 line-test scenarios reached their expected states with both wheel commands at zero. Normal, noisy branch, corner probe and overshoot replays completed the route. Both competition simulations completed two deliveries and returned.
- All 14 staged line-test files match their source files. The board entry reports that hardware is disabled when the verified configuration module is absent.
- The previous integration run passed 12 motion scenarios and nine mission integration checks. The payload loss regressions cover loss and unavailable feedback in transit, plus loss at the second depot before unloading. The last case preserves the first completed delivery.
- Execution of the line-test program on the installed firmware, remaining wiring and sensor feedback, and untethered vehicle runs remain unverified.

## Next checks

1. Confirm the remaining PicoBot connections, isolation and feedback signals with the [hardware bring-up checklist](PHASE1.md).
2. Calibrate steering and verify stop, branch recognition, alignment and full-box parking. Use the [16 November route and upload guide](../line_test_1116/README.md) for the first untethered run.
3. Verify the grabber, presence and polarity sensing, live grip and indicators. Run the full delivery mission through two deliveries and return, then record the revision, calibration and results.
