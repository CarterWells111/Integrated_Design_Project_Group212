# Integrated Design Project - Group 12

Cambridge Engineering IDP, Michaelmas 2, 2026. We are building an autonomous guided vehicle (AGV) that collects packages, identifies their magnetic polarity and delivers them to the correct storage locations.

Track implementation, verification and pending hardware work in [Software progress](docs/STATUS.md).

The [16 November line test](line_test_1116/README.md) has a dedicated route, entry point and board upload guide. Its route goes from the start box via B3L and Loading 4 back to the start box.

## Project guides

- [Hardware bring-up checklist](docs/PHASE1.md)
- [Cargo, grabber and indicators](docs/CARGO.md)
- [Motion, routes and parking](docs/MOTION.md)
- [Course and platform constraints](docs/CONSTRAINTS.md)
- [Sensor-driven adaptive navigation](docs/ADAPTIVE_NAVIGATION.md)
- [Software interfaces and mission state diagram](docs/INTERFACES.md)

From the repository root, with desktop Python 3 available:

```console
python -m unittest discover -s tests -v
python -m tools.simulate
python -m tools.simulate_navigation
python -m tools.simulate_cargo
python -m tools.simulate_motion
python -m tools.simulate_line_test_1116
```

The simulation covers two synthetic packages, N/S destination selection and return. It is not a physical trial. Additional scenarios: `--scenario empty`, `--scenario unknown`, `--scenario stop`, and `--scenario timeout` (the timeout demonstration intentionally exits with code 1).

`tools.simulate_cargo` exercises cargo recognition and manipulation using synthetic raw Hall/presence readings, actuator and held-cargo feedback. Its scenarios include `noise`, `empty`, `unknown`, `stop`, `stalled`, `no_feedback`, and `release_failed`; the last three intentionally fault and exit 1. Calibration bands, logical actuator targets and amber policy in this demonstration are fictitious. The real grabber type is not yet confirmed.

`python main.py` displays a safe, hardware-disabled message. `tools/probe_runtime.py` can be explicitly run on the controller to inspect firmware without configuring pins. Do not automatically upload this entire development repository.

Navigation does not require manual field dimensions or actual body-size inputs. The [event-driven navigator](docs/ADAPTIVE_NAVIGATION.md) follows symbolic junction/arrival events so the same logical route can tolerate varying segment lengths. The course tables share a layout; an arbitrary unknown topology would require additional recognition/exploration. Real sensor/steering adapters, alignment conditions and calibration remain necessary. Course body/mass limits remain mechanical design constraints.

## Course requirements

These requirements come from the supplied M2 task document and introductory lecture. The development setup below includes team choices. Check Moodle and demonstrator clarifications for updates.

| Area | Course requirement |
| --- | --- |
| Robot language | **MicroPython**. The introductory lecture specifies this explicitly. |
| IDE | Any IDE may be used; staff support may vary. No particular editor is mandated. |
| Autonomous operation | After the start button is pressed, no data may be sent to the AGV and no physical assistance may be provided. The competition program must operate independently of a laptop. |
| Package classification | Use magnetic-field measurement. North-pole packages go left and south-pole packages go right when looking at the traffic lights. Show steady red for north and green for south. |
| Operating indication | Use the required yellow/amber operating light. Confirm the start-area behaviour with a demonstrator; see the clarification list below. |
| Traffic lights | Optional additional scoring: stop as required and use the IR signal associated with green to resume. |
| Start/stop | Provide an accessible start/stop button. The software must have an exit. |
| Electrical interface | Sensors/outputs must be electrically isolated from the controller; LEDs require an optical-isolator interface rather than direct Pico drive. Agree the circuit and pinout with the electronics lead. |
| Programming connection | Use the supplied interconnecting cable. The lecture describes it as signal-only; use the specified battery or 12 V supply for power. Stop the program before disconnecting the cable. |
| Software submission | Submit structured, commented source code and an algorithm flowchart. Aim to keep the main code within two A4 pages where possible, with functionality in modules/classes. |

Design constraints that affect software testing:

- Maximum robot mass: 1 kg; preferably 800 g or less. Maximum body dimensions: 200 mm long and 180 mm wide, excluding the grabbing mechanism.
- Packages are approximately 50 +/- 10 mm cubes. They must be carried rather than pushed or dragged, and must not be inverted. During transport they must remain within 30 mm of the ground; loading/unloading may use other heights.
- Test tables have the same layout but differ slightly in surfaces and navigation lines. Calibrate and test for these differences.
- Each competition attempt lasts five minutes. Restarts do not reset the timer. Delivering at least two packages and returning fully to the start box earns additional points.

## Development environment

### Team recommendations

| Component | Recommended setup | Requirement status |
| --- | --- | --- |
| Robot runtime | Raspberry Pi Pico 2 (RP2350) with MicroPython v1.29.0, build `RPI_PICO2` | Confirmed on the bench on 11 November 2026. Verify support libraries and program execution on the board. |
| Editor and board console | [Thonny](https://thonny.org/) for an initial MicroPython connection, REPL access and file transfer | Team recommendation; confirm compatibility with the supplied controller |
| Alternative editor | VS Code with the optional Python, Pylance and MicroPico extensions and `.vscode/settings.json` | Verify the editor connection and file transfer on the board. |
| Version control | Git and this shared GitHub repository | Team workflow |
| Laptop-only tests | CPython 3 for hardware-independent logic, using fake hardware inputs | Optional; desktop success does not establish MicroPython or hardware compatibility |
| Command-line device access | [mpremote](https://docs.micropython.org/en/latest/reference/mpremote.html), if compatible with the supplied controller | Optional development tool, not needed for autonomous operation |

MicroPython has a smaller library and implementation differences from CPython. Use the documentation for the actual installed firmware; do not assume desktop Python packages or syntax are available on the robot. See the [official compatibility documentation](https://docs.micropython.org/en/latest/genrst/).

The bench also confirmed the drive motor pins and mirrored wheel directions. The remaining wiring, sensor feedback and stopping performance need verification. See the [bench evidence](docs/STATUS.md#hardware-evidence-bench-11-november-2026) and [hardware constraints](docs/CONSTRAINTS.md).

Use the scripts in `hardware_tests/` for individual component checks on the board. The directory added in PR #6 includes course examples and sensor libraries. Check example pin assignments against the actual wiring. Use the standalone line test's allowlisted upload for the route program. [Bench test guide](hardware_tests/README.md)

### First connection checklist

1. Clone the repository using its GitHub **Code** menu and open the repository root locally.
2. Obtain the controller specification, supplied example code, connection instructions and sensor specifications from Moodle/the lab.
3. Confirm the supply, isolation circuit and pin assignments with the electronics lead. Use the supplied programming cable and power arrangement.
4. In Thonny, select the MicroPython interpreter appropriate to the confirmed controller and its actual serial port. See [Thonny's MicroPython instructions](https://github.com/thonny/thonny/wiki/MicroPython). If the course controller uses a different workflow, follow the supplied instructions.
5. Once connected and the robot is stationary, inspect the runtime in the device REPL:

   ```python
   import sys
   print(sys.implementation)
   print(sys.version)
   ```

6. Record the confirmed controller model, firmware version, required support-library versions, pinout and working connection procedure in the project documentation. Keep device-specific serial-port names local.
7. Run isolated checks for sensor readings, motor direction, grabber motion, LEDs and start/stop before enabling the complete program.
8. Verify the deployed program starts safely, waits for the start button and completes a run without a live laptop connection. Preserve supplied support files when transferring project modules.

Begin with the supplied firmware and examples. Agree any firmware replacement with the demonstrator after checking compatibility and preserving the course support files.

## Software structure and interfaces

The software separates mission logic, hardware interfaces and board entry points.

```text
main.py               # Hardware-disabled repository entry point
runtime.py            # Cooperative loop shared by mission and line test
mission.py            # Overall task states, bounded retries, stops and timeouts
interfaces.py         # Shared method contracts and status constants
config.py             # Plan/limits; hardware pin map remains unconfigured
timing.py             # MicroPython tick timing and desktop fallback
navigation.py         # Sensor-event execution of symbolic routes
motion.py             # Line following, turns, alignment and parking
cargo.py              # Polarity recognition and feedback-driven grab/drop
indicators.py         # Non-blocking polarity and operating lights
line_test_1116/       # Standalone 16 November route and board launcher
drivers/simulated.py  # Synthetic navigation, cargo and indicator adapters
tools/simulate.py     # Desktop scenarios; no physical hardware
tools/simulate_navigation.py # Same logical route with different event spacing
tools/probe_runtime.py # Explicit runtime inspection; no GPIO/PWM setup
tests/                # Desktop behaviour and shutdown tests
hardware_tests/       # Individual component checks run on the Pico
docs/                 # Technical guides and shared software progress
```

The portable controllers run against synthetic inputs on a desktop. Real adapters need verified wiring and calibrated sensor feedback. See the [interface contract](docs/INTERFACES.md) for the required behaviour.

| Interface | Contract |
| --- | --- |
| `nav.start(target)` | Begin one route to an agreed target identifier while navigation is idle. |
| `nav.update()` | Advance navigation without waiting for the entire journey; return `RUNNING`, `ARRIVED` or `ERROR`. |
| `nav.stop()` | Command zero drive output and cancel the active route. |
| `cargo.begin_inspection()` / `inspect()` | Reset previous-bay evidence, then return `EMPTY`, `N`, `S` or `UNKNOWN`, using confirmed sensing capabilities. |
| `cargo.start(action)` | Begin an agreed `PICK` or `DROP` sequence while the grabber is idle. |
| `cargo.update()` | Advance the sequence and return `RUNNING`, `DONE` or `ERROR` according to documented completion conditions. |
| `cargo.stop()` | Cancel the sequence and place the actuator in its mechanically agreed safe state. |
| `indicators.set_state(state, polarity)` / `update()` / `stop()` | Record the mission mode, service non-blocking indication and apply the clarified stop policy. |

The mission selects destinations, navigation executes routes and motion commands the wheels. All modules use the shared target identifiers, status values and configuration.

The initial mission flow is:

```text
WAIT_FOR_START -> GO_TO_PICKUP -> INSPECT -> PICK
              -> GO_TO_DEPOT -> DROP -> choose next target
              -> next pickup, or RETURN -> DONE
```

Navigation's arrival at home includes stopping fully within the start box; a separate PARK state is not used by this framework.

Determine the inspection position from actual magnetic-sensor performance. Empty locations, uncertain polarity, lost lines, route timeouts and failed action sequences need explicit outcomes and bounded retries. Define what the available sensors can actually confirm; an actuator command alone is not proof that a package was collected.

Every active state must service stop requests. Use incremental updates and elapsed-time checks so movement, grabber actions and traffic-light waiting remain interruptible. On an unhandled error, stop motion and cancel active actions safely.

## Official course dates

These dates are transcribed from the supplied M2 2026 documents. Times are local to Cambridge, Europe/London; check Moodle announcements for later changes.

| Date | Event / deadline |
| --- | --- |
| 10 November | First mentor meeting; two-slide update with Gantt chart and teamwork-session update; use the assigned group slot |
| 16 November | Line-following test on the team's own chassis; morning session, deadline 11:00 |
| 17 November, 09:00 | Peer assessment 1 |
| 19 November | Latest return date for the practice chassis |
| 23 November | Grab test; morning session, deadline 11:00 |
| 26 November, 09:00-11:00 | First competition |
| 1 December, 09:00-11:00 | Final presentations; assigned group slot, ten-minute presentation plus questions |
| 2 December, before noon | Robot hand-in, as required by the task's final-day schedule |
| 2 December, 14:00-16:00 | Final competition |
| 7 December, 16:00 | Technical documentation and peer assessment 2 |

The introductory lecture assessment table contains a conflicting first-competition month. This README uses **26 November**, which agrees with the task timetable and introductory key-dates slide.

## Test records

Record the revision, calibration, scenario, result and failure location for each test. Distinguish desktop simulation, bench checks and autonomous vehicle runs. Keep the latest shared result and pending checks in [Software progress](docs/STATUS.md).

## Hardware and course clarifications

- [ ] Confirm the PicoBot carrier revision and verify the required support libraries on the confirmed Pico 2 firmware.
- [ ] Confirm sensor models, pin assignments, signal levels/polarity, actuator limits and available feedback.
- [ ] Resolve yellow/amber-light behaviour with a demonstrator: task page 4 says it must show whenever powered, while the scoring table on page 5 requires it off in the start area.
- [ ] Confirm the pickup/depot node map and any task-rule updates in Moodle.

## Sources

Course requirements and dates were checked against the supplied documents on 5 November 2026:

- **IDP Task M2.pdf**, M2 2026: task and constraints (pages 1-3), documentation/autonomy/competition/hand-in (page 4), scoring (page 5).
- **Integrated Design Project (IDP)_M2_5Nov2026.pdf**: practice chassis and tests (page 5), mentor deliverables (page 14), software language/IDE/connection rules (page 28).
- Moodle's Getting Started - Software Pico / Micro python, Getting your project started, and Data Sheets and Useful Links pages; [official course examples](https://github.com/CambridgeEngineering/PartIB-Integrated-Design-Project).

The source PDFs are course materials held outside this repository. Consult Moodle for the authoritative copies and clarifications.

Tool references: [Thonny](https://thonny.org/), [Thonny MicroPython guide](https://github.com/thonny/thonny/wiki/MicroPython), [MicroPython documentation](https://docs.micropython.org/), [CPython differences](https://docs.micropython.org/en/latest/genrst/) and [mpremote](https://docs.micropython.org/en/latest/reference/mpremote.html). Tool recommendations reflect the team’s development setup.
