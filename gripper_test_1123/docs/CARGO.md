# Cargo identification, handling and indicators

The controllers run in the mission loop through injected ports. The mechanism determines the action targets, actuator limits and feedback. Use the desktop examples as synthetic fixtures and consult the [software progress](STATUS.md) for project progress.

## Modules

| Entry point | Function |
| --- | --- |
| `cargo.PolarityBands` | Builds disjoint classification bands from labelled north and south readings. |
| `cargo.CargoRecognizer` | Confirms `N`, `S` or `EMPTY` across repeated observations. |
| `cargo.ActionStep`, `cargo.CargoController` | Run configurable pickup and release sequences with feedback and deadlines. |
| `cargo.PackageVerifier` | Samples evidence of a secured or released package after the action sequence. |
| `indicators.StateIndicators` | Displays polarity and applies the configured amber policy. |
| `drivers.ports` | Wraps caller-created ADCs, digital inputs and isolated LED outputs. |
| `tools.simulate_cargo` | Exercises the controllers in `Mission` with synthetic inputs. |

## Identification and calibration

The sensor port returns `(present, hall)` from `sample()`. `present` is `True` when a package is confirmed, `False` when absence is confirmed and `None` when presence is uncertain. `hall` uses the same units as the calibration bands.

- A confirmed package and a Hall reading inside a calibrated band yield `N` or `S`. Confirmed absence yields `EMPTY` independently of the Hall reading. Missing presence evidence or a missing, nonfinite or out-of-band Hall reading for a present package yields `UNKNOWN`. Weak or neutral Hall readings alone leave presence undetermined.
- `CargoRecognizer` requires two consecutive matching observations by default. An unknown or changed classification breaks the streak. A confirmed result consumes the observations that produced it.
- On arrival at each pickup, `Mission` calls `begin_inspection()` to discard evidence and pickup permission from the previous bay.

Use `PolarityBands.from_samples(north_samples, south_samples, margin)` with known north and south packages. Record the sensor position, package orientation and noise margin for the installed assembly. Either polarity may produce the higher reading, and the configuration rejects overlapping bands. Collect empty-bay samples separately to validate the presence signal.

Set `CargoRecognizer.confirmations` within `Limits.inspect_attempts` and leave room for noisy samples. The defaults are two matching samples in at most three attempts. `Limits.inspect_interval_ms` sets the spacing. Each call must return a fresh observation.

## Pickup, transport and release

Configure nonempty `pick_steps` and `drop_steps` using `ActionStep(target, timeout_ms)`. Each `target` is a logical name. The simulation uses `close`, `carry`, `place` and `open`. Select the actual sequence, safe limits and transport height with the mechanism design.

| Port method | Contract |
| --- | --- |
| `actuator.command(target)` | Begin movement and return promptly. The mechanism adapter maps the logical target to a physical command. |
| `actuator.poll(target)` | Return `RUNNING`, `DONE` or `ERROR` from measured feedback. `DONE` means the actuator has reached the target and is holding it safely. |
| `actuator.stop()` | Cancel movement and apply the verified holding or support method. Use a zero PWM command only if it safely supports the mechanism and package. |
| `verifier.begin(action)` | Reset confirmation evidence after the final actuator step completes. |
| `verifier.verify(action)` | Return `RUNNING`, `DONE` or `ERROR` based on evidence that the package is secured or released. |
| `verifier.read_secured()` | Read current holding evidence independently of the action confirmation count. |

`PackageVerifier` uses `inputs.secured()`. `True` means the grip is confirmed, `False` means the gripper is confirmed empty and `None` means evidence is uncertain or unavailable. After movement, verification requires two consecutive matching samples by default. Validate feedback with both a package in the grip and an empty gripper. Jaw position alone establishes the mechanism state.

`PICK` requires a fresh confirmed `N` or `S` reading and an empty grabber. After `PICK/DONE`, `Mission` calls `cargo.check_holding()` before each loaded navigation update. Confirmed loss, uncertain feedback or an invalid sample faults the mission and stops navigation before another movement update. At the depot, `start(DROP)` reads fresh evidence before the first actuator command. `DROP/DONE` adds one delivery to the count. If a package is lost before release is verified, earlier completed deliveries retain their count.

The controller advances at most one stage per `update()`. Action steps and package verification each have a deadline. Size `Limits.cargo_timeout_ms` to cover the entire sequence plus polling overhead. Use timeouts below half the board's tick period and poll promptly so `clock.diff_ms()` can handle wraparound. Completion depends on feedback.

Set `initially_holding` explicitly after checking the grabber. `holding` is `None` during an action or when cargo state is uncertain, and `False` after confirmed loss. Stop and fault are latched. After checking the mechanism and package, recovery requires a new controller and a known navigation pose.

## Indicators

`StateIndicators(outputs, clock, policy, blink_half_period_ms)` uses `AmberPolicy(waiting, active, stopped)`. Choose `OFF`, `ON` or `BLINK` for waiting and active modes. Choose a steady `ON` or `OFF` for the terminal mode because the loop stops updating. The course wording for amber in the start area still needs clarification. The desktop fixture uses `OFF`, `BLINK`, `OFF`.

Red is steady for north and green is steady for south. With no classified polarity, both are off. Stopping retains a known polarity. `set_state()` applies the output immediately, and `update()` advances amber timing without a delay. The controller suppresses unchanged writes and lets shutdown retry after a failed write.

`drivers.ports.IsolatedIndicatorOutputs` takes an explicit active level for each of the three outputs and turns off the old colour before enabling the new one. The caller creates the pins and verifies power-up levels, optocoupler isolation and failure behaviour.

## Desktop checks

```console
python -m unittest discover -s tests -v
python -m tools.simulate_cargo
python -m tools.simulate_cargo --scenario noise
python -m tools.simulate_cargo --scenario empty
python -m tools.simulate_cargo --scenario unknown
python -m tools.simulate_cargo --scenario stop
python -m tools.simulate_cargo --scenario stalled
python -m tools.simulate_cargo --scenario no_feedback
python -m tools.simulate_cargo --scenario release_failed
```

The last three scenarios should end in `FAULT` with exit code 1. Unconfirmed pickup prevents depot travel. Unconfirmed release leaves the delivery count unchanged. Unit tests cover cross-bay evidence, interruptions in each action phase, I/O errors and clock wraparound.

## Bench procedure

1. Agree the mechanism, movement range, holding and release evidence, and how to support a package safely at stop.
2. Verify wiring, isolation and initial output levels before connecting the actuator adapter. Use course scripts that move hardware only as deliberate bench demonstrations.
3. Capture real Hall, presence and grip data, then set the calibration, feedback thresholds and timing guards.
4. Test empty bays, both polarities, different package sizes, stalls, incomplete grips or releases, and stop requests during each phase. Check the allowed carrying height and package stability in motion.
5. Integrate with navigation. `ARRIVED` must mean stationary and aligned. `PICK/DONE` permits departure and `DROP/DONE` counts the delivery. Confirm each on the actual robot.
