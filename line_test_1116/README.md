# 16 November line following test

Use the chassis built by the team. Start autonomously from the start and finish box, travel to a chosen rack to simulate pickup and turn, then stop at a chosen loading area to simulate unloading. Finish by returning to the box. The vehicle runs untethered throughout and executes the route on board after the start signal. The test instructions show three observed attempts. Page 3 of the task sheet gives the deadline of 11:00 on 16 November. Page 4 prohibits sending data to the vehicle or providing physical assistance after it starts.

This configuration follows the yellow **B3L → Loading 4** example on the lower level of the right outer loop. The simulated pickup and unload each use a configurable pause of 800 ms by default, after the vehicle has been confirmed stationary. The competition mission in `mission.py` handles actual pickup and unloading, polarity identification, and payload loss protection.

## Route and implementation steps

Directions refer to the diagram and the vehicle's heading at each step. The vehicle starts inside the box facing right in the diagram and returns facing left. Sensor events advance all three legs.

| Leg | Route | Completion evidence |
| --- | --- | --- |
| 1 | Leave the box heading right, crossing its central T straight if it is ahead of or under the sensors → turn left at the southeast corner to head north → continue straight past Loading 3, Loading 4, B1L and B2L → turn left into B3L | Identify B3L, confirm alignment, command zero speed, and verify that the vehicle has stopped. Begin the simulated pickup pause. |
| 2 | Make a U-turn after the pickup pause at B3L → turn right onto the outer line to head south → continue straight past B2L and B1L → turn right into Loading 4 | Identify Loading 4, confirm alignment, command zero speed, and verify that the vehicle has stopped. Begin the simulated unload pause. |
| 3 | Make a U-turn after the unload pause at Loading 4 → turn right onto the outer line to head south → continue straight past Loading 3 → turn right at the southeast corner to head west → enter the box | Confirm the correct approach heading, verify that the entire vehicle is inside the box and stationary, and then report completion. |

1. **Attempt control.** Use `runner.py` to execute one attempt. Wait for a physical start event and recheck the starting pose before moving. Stop requests remain active during travel, at stations, and during simulated pickup and unload pauses. For another attempt, confirm the vehicle placement again and start a new mission.
2. **Route validation.** Check the headings, corners, T-junction merges, branches, and stations in `route.py` against the physical track. Each checked junction must report the outgoing branches specified by the route. Junctions with the same pattern rely on their observed order, stable clearance between junctions, and recognizable station evidence. Sensor observations advance the route over different segment lengths, and timeouts bound the waits.
3. **Feedback calibration.** Collect raw sensor readings and wheel speed feedback at known poses. Verify the stopping positions at B3L and Loading 4, the exits for both U-turns, and the boundary and central T-junction inside the finish box. Use observable physical conditions to supply `station`, `aligned`, `turn_exit`, `stationary`, and `parked`. The text in the diagram supplies the configuration labels.
4. **Bench and track checks.** Verify start and stop, then complete all three legs at low speed before adjusting approach speeds and timeouts. Retest wrong junctions, sustained line loss, incomplete U-turns, invalid starting poses, incomplete parking, and stop requests during the run. Keep the wheels stopped after termination. The software timeouts are team settings. The course's five-minute rule applies to the official competition.

The first route step is an `OPTIONAL_JUNCTION` for the box's central T. It crosses straight when the confirmed first branch set is `LEFT` and `STRAIGHT`. If the first confirmed junction is the `LEFT`-only southeast elbow, the navigator skips that departure step and begins the left turn immediately. Starting before, on or past the box T is supported. A repeated T or unrelated branch set faults the route. Time alone cannot skip this step.

`CHECKED_JUNCTION` validates the outgoing branch set for corners, straight crossings, and merges. On the return, a verified aligned approach signal allows the vehicle to continue slowly on the straight branch of the central T-junction inside the box. Completion requires both `parked` and physical standstill. Turning clearance, repeated junction recognition, and the full parking criteria still require physical verification.

After the southeast turn north, B3L is the fifth confirmed junction with a left branch and a straight continuation. The first four are straight crossings. After leaving B3L and merging south, Loading 4 is the third confirmed junction with a right branch and a straight continuation. The first two are straight crossings. The box T, corners, and merges are separate route events.

## Four-sensor calibration

Read the four line sensors in `FRONT`, `REAR`, `LEFT`, `RIGHT` order. Supply a measured background reading, a measured line reading, and a normalized threshold for each channel to `motion.FourSensorCalibration(background, line, thresholds)`, using that same order for all three sequences. The steering error is the normalized right reading minus the normalized left reading.

For sensors with digital comparator outputs, `drivers.motion_ports.DigitalMotionInputs` reads four ordered `Pin.value()` inputs as `0` or `1` and combines them with the physical feedback provider. Confirm the GPIO and measured polarity of each fitted sensor. The GP18 component example covers one digital input. [Bench test guide](../hardware_tests/README.md)

Use the same channel order for the four bits in each ordinary track and junction pattern. Capture readings on the chassis for ordinary track and for each expected branch set, including both directions of travel where the route uses them. The observed patterns must distinguish ordinary track from junctions and identify the branch sets required by the route. After each junction, the next count requires consecutive `(1, 1, 0, 0)` ordinary track samples while the vehicle is moving.

To confirm that the vehicle has reacquired the line after a turn, both `FRONT` and `REAR` must detect the line in a configured ordinary track pattern, and the steering error must be within `center_tolerance`. Left and right turns and U-turns also require independent, verified `turn_exit` feedback. Turns still require confirmed standstill, and finishing requires separate evidence that the whole vehicle is inside the box.

## Junction alignment before a turn

`LineTestMotion` stops at a confirmed side junction and checks fresh samples at standstill. Before pivoting, it requires the expected branch signature and a line reading on the sensor on the side of the turn. If the vehicle coasts past the junction, the search probes in reverse first. When waiting for a junction and only the rear sensor detects the line, it probes forward first. While a front or rear sensor provides a line reference, the search uses short pulses at low, equal power on both wheels and waits for standstill before changing direction. A stop request, loss of reference or exhausted search limits ends the search with both wheels commanded to zero.

The all-high startup pattern `(1, 1, 1, 1)` is handled as a start patch only from a verified starting pose. Junction order, turn exit feedback, standstill, and full parking evidence still apply throughout the route.

Configure `SEARCH_SETTINGS` on the chassis. `power` sets the low wheel command used during a probe, `pulse_ms` limits each pulse, `timeout_ms` limits the search including time spent confirming candidate patterns, `max_pulses` limits the number of probes, and `confirmations` sets the required number of stopped matching samples. Verify that the search stays within the original junction. The navigation turn deadline covers alignment and the pivot and can be set through `NAVIGATION_SETTINGS`.

## File layout

| Location | Purpose |
| --- | --- |
| `line_test_1116/` | Route, mission state machine, junction alignment controller, and board entry point source for this test. |
| Root `runtime.py`, `motion.py`, `navigation.py`, `timing.py`, `interfaces.py`, and hardware ports | Runtime and motion modules shared by both modes. |
| Root `main.py`, `mission.py`, `cargo.py`, and `config.py` | Default repository entry point and competition delivery modules. |
| `tools/` and `tests/` | Desktop demos, upload staging, and tests. |
| `hardware_tests/` | Individual component checks for the Pico, with course example libraries. |
| `local/line_test_1116_upload/` | Generated MicroPython upload directory with the dedicated `main.py` and required modules. |

## Board configuration and upload

The bench controller is a Raspberry Pi Pico 2 (RP2350) running MicroPython v1.29.0, build `RPI_PICO2`. The hardware template's `build_drive(Pin, PWM)` helper uses the bench-confirmed left motor 4 (DIR GP7, PWM GP6, forward sign `-1`) and right motor 3 (DIR GP4, PWM GP5, forward sign `+1`). `DRIVE_PWM_HZ` defaults to the 1 kHz setting used by the motor test. The bench runs verified movement in both directions. Measure drift, speed versus duty and stopping distance before tuning the run. [Bench evidence](../docs/STATUS.md#hardware-evidence-bench-11-november-2026)

1. Confirm the remaining wiring and start signal on the bench. Fill the blank `SENSOR_CHANNELS`, `LINE_BACKGROUND`, `LINE_WHITE`, `LINE_THRESHOLDS`, `TRACK_PATTERNS`, `JUNCTION_PATTERNS`, `SPEED_PROFILES`, `MOTION_SETTINGS`, and `SEARCH_SETTINGS` using verified settings and measurements from the actual chassis. [Hardware configuration template](line_test_hardware.example.py)
2. Create `line_test_hardware.py` from the template. Its `build_hardware(clock, sensor_channels)` hook returns `inputs`, `drive`, `buttons`, `indicators`, and `start_facing_east` in that order. Use the drive helper inside the hook and keep hardware initialization out of imports. Supply fresh physical feedback for standstill, turn exits, station identity, alignment and parking. The template's `build_ports(clock)` assembles `LineTestMotion` using `FourSensorCalibration`, `route.HOME_MARKER`, and the configured motion and search settings. Confirm the button wiring and use debounced physical start and stop events. The start check also verifies that the vehicle is inside the box, aligned, and stationary.
3. Use isolated light outputs and a verified amber light policy for `indicators`. Check the wording on pages 3 to 5 of the task sheet about flashing during operation, illumination when powered, and switching the light off in the box with a demonstrator. Polarity remains `None` during simulated pickup and unload.
4. Run `python -m tools.build_line_test_upload` from the repository root. The tool stages 14 allowlisted Python files in `local/line_test_1116_upload/` by default, including `line_test_1116/track_motion.py`. It uses `board_main.py` as the staged `main.py`. The destination must be new or empty. Use `--output` to specify a different directory.
5. Stop the previous program on the board and back up its entry point and configuration. Copy the staged Python files with their relative paths, then add the verified `line_test_hardware.py`. Keep the course firmware and support files. The entry point requires the hardware module and an explicit `ENABLE_LINE_TEST = True` to run. Enable the test after bench checks pass and verify that it waits for the physical start button before running untethered.

## Local regression checks

```powershell
python -m tools.simulate_line_test_1116
python -m tools.simulate_line_test_1116 --scenario wrong_junction
python -m tools.simulate_line_test_1116 --scenario uturn_unconfirmed
python -m tools.simulate_line_test_1116 --scenario parking_unconfirmed
python -m tools.simulate_line_test_1116 --scenario overshoot
python -m tools.simulate_line_test_1116 --scenario noisy_branch
python -m tools.simulate_line_test_1116 --scenario corner_probe
python -m tools.simulate_line_test_1116 --scenario alignment_failed
python -m tools.simulate_line_test_1116 --scenario stop_during_search
python -m unittest discover -s tests -v
```

The normal replay should complete all three legs and both U-turns. The overshoot, noisy branch, and corner probe scenarios exercise junction alignment. A failed search should end in `FAULT` with exit code 1, and a stop during search should end in `STOPPED`. Both wheel commands should be zero at the end of every scenario. The synthetic samples verify execution order. Test the program on the installed firmware and verify the remaining wiring, physical feedback and untethered operation on the vehicle.
