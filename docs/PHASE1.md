# Hardware bring-up checklist

Use this checklist to bring the software onto the robot. See [software progress](STATUS.md) for implementation progress, [constraints](CONSTRAINTS.md) for course requirements, and the [interface contract](INTERFACES.md) for adapter behaviour. Leave each item open until there is physical evidence.

## Controller and electrical setup

- [ ] Verify the actual controller and carrier revision, installed MicroPython firmware and required course libraries. Run `tools/probe_runtime.py` explicitly on the controller to inspect the runtime without configuring pins or energising outputs. Use the controller result as firmware evidence.
- [ ] Verify power, signal voltage, electrical isolation, GPIO assignments, initial output levels and button polarity. Use the actual wiring diagram to confirm any pin numbers from course examples.
- [ ] Verify the motor directions, zero drive behaviour and accessible start and stop inputs. Measure stop response while waiting, moving and operating the grabber.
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

`python -m tools.simulate --scenario timeout` exercises the fault path and exits with code 1. These demos use synthetic inputs. `python main.py` displays the hardware-disabled message. The [16 November line test](../line_test_1116/README.md) documents its separate board entry and allowlisted upload. Avoid syncing the entire development directory to the controller.

The repository includes optional VS Code extensions. The course examples recommend MicroPico for Pico connection. Verify the editor connection and board REPL on the actual controller before transfer.
