# Software interface contract

These contracts are consumed by `Mission`. Cargo, indicators and motion have portable controllers exercised with synthetic inputs. Real hardware details still need agreement with the electronics and mechanics leads. Inheritance from `interfaces.py` is optional. The method and return value contracts apply to all adapters.

## Navigation

| Method | Meaning |
| --- | --- |
| `start(target)` | Begin one route while idle. Must not wait until arrival. Target is a shared string identifier. |
| `update()` | Return `RUNNING`, `ARRIVED` or `ERROR`. `ARRIVED` means the vehicle is stopped and aligned for the next operation. |
| `stop()` | Promptly cancel the route and command zero drive; safe and repeatable when idle as well. |

When the home target returns `ARRIVED`, parking must meet the full-start-box requirement. The mission has no independent positioning sensor to confirm this. Navigation retains arrival status until another route starts or it is stopped.

No metric coordinates or manual field dimensions are required. Route configuration defines symbolic station locations, arrival directions and observable alignment and stop conditions. `ARRIVED` means physically stopped and ready for the next operation, rather than merely seeing any line or waiting a preset time. See [adaptive navigation](ADAPTIVE_NAVIGATION.md).

The mission plan defines an ordered pickup list, the home target and `(pickup, N/S) -> depot` mappings. Navigation uses symbolic routes and reads feedback from motion. This preserves the upper/lower context when choosing a left/right depot. Demo route instructions are synthetic, not the actual table route.

## Sensor-driven motion

`navigation.EventNavigation` implements the Navigation contract using these methods on the Motion adapter:

| Method | Contract |
| --- | --- |
| `observe()` | Return `line_visible` (bool), `branches` (None or observed LEFT/STRAIGHT/RIGHT choices), `marker` (optional aligned-station candidate), and `blocked` (bool obstacle observation). `LineMotion` also supplies `stationary` (bool). |
| `follow_line()` | Apply one bounded feedback-control update using current line readings. |
| `begin_turn(direction)` | Start a junction maneuver or explicit UTURN, then return. |
| `update_turn()` | Return RUNNING/DONE/ERROR from real turn/reacquisition feedback. |
| `stop()` | Cancel motion and command zero outputs; safe to repeat. |

Routes contain `(JUNCTION, direction)`, `(MANEUVER, UTURN)` and `(MARKER, label)` steps. They are keyed by known start/destination states, including agreed arrival direction. No distance is stored. Junctions and markers are confirmed across observations; junction counting rearms after stable clearance. Only a physically justified final marker/alignment event produces ARRIVED.

`(CHECKED_JUNCTION, (direction, branches))` also checks the observed outgoing branch set before starting a turn. The 16 November test uses it for the diagram's elbows, merges and pass-through junctions. At the final parking marker, `LineMotion` can provide `parking_approach` from an aligned home observation before full entry. A verified straight continuation through the box junction can then proceed at approach speed. Arrival still requires the full parking marker and stationary samples.

`(OPTIONAL_JUNCTION, (STRAIGHT, branches))` is valid only as the first step, immediately before a `CHECKED_JUNCTION` with a different branch set. It arms detection from the first observation to support starting on a junction. A confirmed first junction selects either the optional crossing or the next checked turn. An unrelated signature faults. This supports departure before, on or past the start-box T without a timed skip. Compiled routes are revalidated after combining legs.

With `stationary` feedback, navigation commands zero on the first marker candidate and counts subsequent stationary observations while the marker persists. Legacy adapters that omit `stationary` supply a marker that already establishes a stopped pose. `LineMotion` qualifies its home marker with full parking evidence and always provides stationary feedback. Navigation checks that routes to the parking target end at that marker. The parking target defaults to `initial_location` and can be set to `plan.home` when starting at another pose. See [Motion](MOTION.md) for sensor, drive and route configuration.

## Cargo

| Method | Meaning |
| --- | --- |
| `begin_inspection()` | Called once after navigation arrives at each pickup; discard previous-bay evidence and stale PICK permission. No actuator movement. |
| `inspect()` | Return `EMPTY`, `N`, `S` or `UNKNOWN` promptly. The distinction between EMPTY and weak/uncertain magnetic data must be physically justified. |
| `check_holding()` | Read fresh, non-blocking evidence while carrying. Return `True` for secured, `False` for confirmed absent, or `None` for unavailable or uncertain feedback. No actuator movement. |
| `start(action)` | Begin one `PICK` or `DROP` action while idle, then return. For `DROP`, read fresh held-payload evidence after arrival and before the first actuator command. Raise if the load is absent or its state is uncertain. |
| `update()` | Return `RUNNING`, `DONE` or `ERROR`; no long waits. |
| `stop()` | Cancel progression and enter the mechanically agreed safe condition. Do not assume releasing a held package is safe. |

After `PICK/DONE`, the mission starts travel to the selected depot. Before each loaded navigation update, it checks live holding evidence. Confirmed loss, unavailable feedback or an invalid sample faults the mission and stops navigation before another drive update. At arrival, `DROP` requires a fresh successful holding check. Only `DROP/DONE` increments the software delivery count. Earlier completed deliveries retain their count on a fault.

`cargo.CargoController` implements this contract with calibrated `CargoRecognizer`, configured `ActionStep` sequences, an actuator command/poll/hold port and a separate package verifier. This implementation requires target feedback followed by fresh secured/released evidence; timers only fault. New pickup sessions reset partial classifications. See [Cargo](CARGO.md) for low-level port contracts, calibration and guard configuration. The real mechanism is not yet selected.

## Indicators

- `set_state(state, polarity)` records the new mission mode and optional `N`/`S` polarity.
- `update()` is serviced each active mission tick, including waiting for start. Use it for non-blocking light timing when applicable.
- `stop()` applies the clarified safe indication policy. The simulation records events; it does not choose unresolved physical amber-light behaviour.

`indicators.StateIndicators` implements red=N / green=S with mutually exclusive outputs and non-blocking amber timing. An explicit `AmberPolicy` is required; no real course policy is selected. Stop latches, retains known polarity and applies a steady stopped amber choice because terminal missions are no longer serviced. `drivers.ports.IsolatedIndicatorOutputs` switches the old color off before enabling the new one, using caller-supplied outputs and explicit active levels. Actual isolation/initial pin levels remain electronics work.

## Clock and buttons

- Clock: `now_ms()`, `diff_ms(newer, older)`, `sleep_ms(duration)`. `timing.SystemClock` uses MicroPython ticks when available, otherwise a monotonic desktop clock.
- Buttons: `read()` returns `(start_requested, stop_requested)`. The real adapter owns wiring, polarity and debounce. STOP overrides simultaneous START.
- `main.run()` polls buttons, advances one mission step and sleeps for the configured short interval. It attempts mission shutdown on exceptions and keyboard interruption.
- The 10 ms default poll interval is provisional. Measure stop latency and adapter duration on the actual robot.
- The reusable `main.run()` has no metric-profile gate. Its actual use requires real adapters, verified start/stop and calibrated sensor/actuator behaviour; the default `main.py` still instantiates no hardware.

## Lifecycle and errors

```mermaid
stateDiagram-v2
    [*] --> WAIT_FOR_START
    WAIT_FOR_START --> GO_TO_PICKUP: start
    GO_TO_PICKUP --> INSPECT: arrived
    INSPECT --> PICK: N or S
    INSPECT --> GO_TO_PICKUP: empty / retries exhausted; next pickup
    INSPECT --> RETURN: no pickups remain
    PICK --> GO_TO_DEPOT: action done
    GO_TO_DEPOT --> DROP: arrived
    DROP --> GO_TO_PICKUP: done; more work
    DROP --> RETURN: quota / pickup list complete
    RETURN --> DONE: arrived and parked
    WAIT_FOR_START --> STOPPED: stop
    GO_TO_PICKUP --> STOPPED: stop
    PICK --> STOPPED: stop
    GO_TO_PICKUP --> FAULT: timeout / error
```

The diagram shows representative stop/fault edges; **every nonterminal state** accepts stop and every adapter error/invalid status causes FAULT. An empty plan starts RETURN directly. Terminal states are DONE, STOPPED and FAULT, with no automatic restart.

The current plan visits its configured pickup list once and returns when the delivery quota or list is exhausted. Dynamic replenishment, traffic-light scoring and real sensing/actuator wiring remain later work. The mission, motion and cargo controllers run together in desktop tests with synthetic ports.
