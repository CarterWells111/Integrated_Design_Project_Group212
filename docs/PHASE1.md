# Hardware bring-up checklist

Use this checklist to bring the software onto the robot. See [software progress](STATUS.md) for implementation progress, [constraints](CONSTRAINTS.md) for course requirements, and the [interface contract](INTERFACES.md) for adapter behaviour. Leave each item open until there is physical evidence.

## Controller and electrical setup

- [x] Identify the bench controller and its firmware. The REPL reported Raspberry Pi Pico 2 (RP2350) with MicroPython v1.29.0, build `RPI_PICO2`, on 11 November 2026. [Bench evidence](STATUS.md#hardware-evidence-bench-11-november-2026)
- [x] Verify drive motor channels and forward and reverse directions on the bench. Motor 4 drives the left wheel and motor 3 drives the right wheel. [Bench evidence](STATUS.md#hardware-evidence-bench-11-november-2026)
- [ ] Verify the carrier revision, required course libraries and the board connection workflow. To recheck the runtime, run `tools/probe_runtime.py` explicitly on the controller without configuring pins or energising outputs.
- [ ] Verify power, signal voltage, electrical isolation, remaining GPIO assignments, initial output levels and button polarity. Use the actual wiring diagram to confirm any pin numbers from course examples.
- [ ] Verify zero drive behaviour and accessible start and stop inputs. Measure stop response while waiting, moving and operating the grabber. Measure straight-line drift, speed versus duty and stopping distance on the chassis.
- [ ] Verify red and green indication and the isolated light outputs. Clarify the amber start-area rule with a demonstrator, then set the physical `AmberPolicy` explicitly.

## Motion and route feedback

- [ ] Confirm the symbolic IDs and arrival headings for home, pickups and depots. Record directed junction and station sequences and verify the available branch, turn and alignment observations. Keep the upper and lower destination mappings distinct. See [event-driven navigation](ADAPTIVE_NAVIGATION.md).
- [ ] Record raw line and background readings, calibrate the fitted sensors, and verify line following, stable junction recognition and correct turn exits. Confirm that pickup alignment still works when the bay is empty. See the [motion guide](MOTION.md).
- [ ] Verify standstill and alignment at each handoff and evidence that the whole robot is inside the start box at the end. Test different tables, loaded motion and ramps. Record practice chassis settings separately and revalidate on the final chassis.

## Cargo and integrated operation

- [ ] Record raw Hall readings for no magnet, N and S at different distances and orientations. Establish polarity bands, the uncertain region and an independent package presence signal. Repeat calibration after installation.
- [ ] Verify the grabber's safe travel, actuator targets, completion feedback and safe holding on stop. Verify reliable grip and release evidence, including live grip during travel and before unloading. See the [cargo guide](CARGO.md).
- [ ] Confirm the chassis, grabber and stable wiring are available for integrated testing. Verify pickup, loaded travel, unloading and parking, including stop and fault paths. Apply the course size, mass and lift limits to the physical design.

## Local verification and board entry

From the repository root, run the test suite and desktop demos.

```powershell
python -m unittest discover -s tests -v
python -m tools.simulate
python -m tools.simulate_navigation
python -m tools.simulate_cargo
python -m tools.simulate_motion
python -m tools.simulate --scenario empty
python -m tools.simulate --scenario unknown
python -m tools.simulate --scenario stop
```

`python -m tools.simulate --scenario timeout` exercises the fault path and exits with code 1. These demos use synthetic inputs. `python main.py` displays the hardware-disabled message. The [16 November line test](../line_test_1116/README.md) documents its separate board entry and 14-file allowlisted upload.

Use individual scripts from `hardware_tests/` for bench checks on the Pico. Choose the component script and any matching libraries, and confirm its wiring before running it. Some scripts energise outputs or loop when imported. Keep bench scripts separate from the line test upload. [Bench test guide](../hardware_tests/README.md)

The repository includes optional VS Code extensions. The course examples recommend MicroPico for Pico connection. Verify the editor connection and board REPL on the actual controller before transfer.
