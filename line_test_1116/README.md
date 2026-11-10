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

## File layout

| Location | Purpose |
| --- | --- |
| `line_test_1116/` | Route, mission state machine, and board entry point source for this test. |
| Root `runtime.py`, `motion.py`, `navigation.py`, `timing.py`, `interfaces.py`, and hardware ports | Runtime and motion modules shared by both modes. |
| Root `main.py`, `mission.py`, `cargo.py`, and `config.py` | Default repository entry point and competition delivery modules. |
| `tools/` and `tests/` | Desktop demos, upload staging, and tests. |
| `local/line_test_1116_upload/` | Generated MicroPython upload directory with the dedicated `main.py` and required modules. |

## Board configuration and upload

1. Confirm the board, firmware, wiring, and start signal. The last check of remote `main` found no verified electronics configuration. Confirm the interfaces on the bench and use the [hardware configuration template](line_test_hardware.example.py).
2. Provide `line_test_hardware.py` with a `build_ports(clock)` function. Keep module imports limited to declaring configuration. Initialize hardware inside `build_ports` with drive outputs at zero. Return the four named arguments `motion`, `buttons`, `indicators`, and `start_facing_east`. Use `LineMotion` for `motion`, with `home_marker` set to `route.HOME_MARKER`. Use debounced physical start and stop events for `buttons` and accept a new press after power-up. The start check also verifies that the vehicle is inside the box, aligned, and stationary.
3. Use isolated light outputs and a verified amber light policy for `indicators`. Check the wording on pages 3 to 5 of the task sheet about flashing during operation, illumination when powered, and switching the light off in the box with a demonstrator. Polarity remains `None` during simulated pickup and unload.
4. Run `python -m tools.build_line_test_upload` from the repository root. The destination must be new or empty. Use `--output` to specify a different directory. The tool stages only the allowlisted files and takes the board entry point from `board_main.py`.
5. Stop the previous program on the board and back up its entry point and configuration. Copy the staged Python files with their relative paths, then add the verified `line_test_hardware.py`. Keep the course firmware and support files. The entry point requires the hardware module and an explicit `ENABLE_LINE_TEST = True` to run. Enable the test after bench checks pass and verify that it waits for the physical start button before running untethered.

## Local regression checks

```powershell
python -m tools.simulate_line_test_1116
python -m tools.simulate_line_test_1116 --scenario wrong_junction
python -m tools.simulate_line_test_1116 --scenario parking_unconfirmed
python -m unittest discover -s tests -v
```

The normal replay should complete all three legs and both U-turns, ending with zero commands on both wheels. Fault scenarios should end in `FAULT` with exit code 1. The synthetic samples verify execution order. Firmware, wiring, physical feedback, and untethered operation still need separate acceptance checks on the board.
