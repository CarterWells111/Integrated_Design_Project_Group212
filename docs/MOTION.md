# Line following, turns and parking

`LineMotion` supplies sensor observations and wheel control to `EventNavigation`. The desktop demo connects navigation, cargo and indicators through the same mission loop using synthetic inputs. See the [software progress](STATUS.md) for integration and hardware progress.

## Ports and calibration

- `drivers.motion_ports.AnalogMotionInputs` reads caller-created ADC channels in left-to-right order. It combines the ordered readings with feedback from the same update. The feedback provider supplies the fields described below.
- `drivers.motion_ports.DifferentialDrive` takes two motor ports and an explicit forward sign of `-1` or `1` for each side. Each motor's `write(command)` accepts a signed value in `[-1, 1]`. The motor adapter handles PWM, electrical isolation and reversals. If a write fails, the wrapper attempts zero on both wheels.
- `motion.LineCalibration` takes background and on-line reference values for each channel. Sensor positions range from `-1` at the left to `1` at the right and increase across zero. The code normalizes each channel independently, including when a line lowers the raw reading. Set the detection threshold from measured samples.
- Configure ordinary track patterns and separate junction patterns with their available `LEFT`, `STRAIGHT` and `RIGHT` branches. For example, `(0, 0, 1, 0, 0)` represents only the centre channel detecting the line in a five-channel array. Measure the patterns on the installed array. An unrecognized pattern pauses line following until the signal recovers or navigation times out.
- `motion.SpeedProfile` provides the line-following command, turning command and per-wheel limit for each combination of load and ramp state. The approach limit also applies near stations and during straight junction crossings. Use the desktop values only in synthetic runs.

On the bench, first verify both wheel directions and the zero command. Record multiple samples per channel on the line and background to check that the readings separate reliably. Record centred, offset and junction patterns along the practice track. Confirm correction direction, stopping and turns at low speed before tuning gain and speed profiles. Repeat after changing the chassis, sensor position or payload.

## Motion feedback

`LineMotion.observe()` reads one fresh sample for a single `follow_line()` or `update_turn()` call. The input provider supplies the following fields.

| Field | Evidence |
| --- | --- |
| `line` | Raw readings in left-to-right order, with one value per calibrated channel. |
| `stationary` | Boolean that establishes the robot has stopped, such as validated wheel speed feedback. |
| `blocked` | Boolean observation that the path is obstructed. Its coverage depends on the fitted sensors. |
| `loaded`, `ramp` | Current load and terrain state. `Mission` checks `cargo.check_holding()` before each loaded navigation update and stops on loss or unavailable evidence. Ramp state may come from a verified sensor or route event. |
| `station`, `aligned` | Station label and confirmation of the agreed approach pose. A pickup station needs an identification and alignment signal that also works when empty. |
| `parked` | Evidence that the whole robot is inside the start box. Parking also requires alignment and stationary feedback. |
| `turn_exit` | `LEFT`, `RIGHT` or `UTURN` when the requested exit is verified. `None` indicates no confirmed exit. Verify the signal for each permitted turn. |

The controller steers from the measured line position. It commands zero when the line is lost and can resume if a recognized pattern returns within the recovery window. A pivot needs evidence of departure from the original line, clearance of the previous exit signal and a centred line at the requested exit. For `STRAIGHT`, the controller issues a limited forward command and checks for movement on ordinary track before confirming the exit. It then commands zero and counts consecutive stationary observations. Set the pivot direction for `UTURN` explicitly. Persistent loss of line or turn evidence ends in a timeout.

`station` applies the approach speed limit, and `aligned` produces a candidate arrival marker. For the final home target, an aligned observation before full entry produces `parking_approach`. If the start-box junction offers verified straight continuation, navigation follows it at approach speed. With `parked` and `aligned`, `LineMotion` emits the home marker. Navigation commands zero and checks subsequent stationary samples while the marker persists before returning `ARRIVED`. `Mission` inspects or unloads cargo only after confirmed arrival.

## Symbolic routes

`routes.build_mission_routes(plan, legs)` takes a `MissionPlan` and a directed leg table. Each `(source, target)` key identifies a station and heading at each end. Every leg ends in an observable `MARKER`. The route builder checks reachable transitions for both polarities, skipped pickups and the delivery quota. It prefers a direct leg, then searches for the path with the fewest legs. Intermediate markers become arrival checkpoints.

Verify the station names, departure and arrival headings, relative turns and observable events on the table. The pose at each checkpoint must match the next leg's start pose. Configure timeouts for the complete route, including checkpoints. The route table uses event order and headings, so field lengths are unnecessary.

`CHECKED_JUNCTION` steps specify the expected branch set as well as the requested direction. Navigation compares the observed set before turning. The [standalone line test](../line_test_1116/README.md) uses these checks at elbows, merges and crossings.

`EventNavigation` checks that the final `MARKER` for the parking target agrees with `LineMotion.home_marker` when configured and again when starting that route. The parking target defaults to `initial_location`. Set `parking_target=plan.home` when starting at another known pose.

## Desktop checks

```console
python -m unittest discover -s tests -v
python -m tools.simulate_motion
python -m tools.simulate_motion --straight-samples 20
python -m tools.simulate_motion --scenario empty
python -m tools.simulate_motion --scenario transient_loss
python -m tools.simulate_motion --scenario stop
```

The normal demo exercises pickup, indications, motion and return through the shared loop. The `lost_line`, `stalled_turn`, `parking_unconfirmed`, `blocked` and `run_timeout` scenarios should end in `FAULT` with exit code 1. `run_timeout` advances the synthetic clock to the five-minute guard.

`payload_lost` and `payload_feedback_unavailable` should stop with zero deliveries. `payload_lost_at_depot` removes the second package after arrival and before the release command, so the first completed delivery remains counted. All three cases should end in `FAULT` with both wheel commands at zero.

For physical acceptance, record bench direction and stopping results, the practice route, five line-following runs on the final chassis, one delivery and two deliveries with full parking. Record loaded ramps, turns, different tables, loss of line and stop requests separately. Validate the firmware, sensor feedback and physical motion on the actual robot.
