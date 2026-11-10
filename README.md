# Integrated Design Project - Group 12

Cambridge Engineering IDP, Michaelmas 2, 2026. We are building an autonomous guided vehicle (AGV) that collects packages, identifies their magnetic polarity and delivers them to the correct storage locations.

The team currently has **two software developers**. This README records the course requirements, our proposed development setup, responsibilities and accelerated milestones.

**Current status:** A's cargo, grab/drop and indicators work with B's calibrated line following, feedback turns, route coverage checks and parking in desktop integration. Hardware bring-up, real route signals and physical validation remain open.

## Start here: Software A, phase 1

- [A's phase-1 checklist (Chinese)](docs/PHASE1.md)
- [A's cargo, grabber and indicators: configuration and testing (Chinese)](docs/A_SUBSYSTEMS.md)
- [B's motion, routes and parking: configuration and testing (Chinese)](docs/B_SUBSYSTEMS.md)
- [Course/platform evidence and software constraints](docs/CONSTRAINTS.md)
- [Sensor/event-driven adaptive navigation (Chinese)](docs/ADAPTIVE_NAVIGATION.md)
- [A/B interface contract and state diagram](docs/INTERFACES.md)
- [Working status and verification](docs/STATUS.md)

From the repository root, with desktop Python 3 available:

```console
python -m unittest discover -s tests -v
python -m tools.simulate
python -m tools.simulate_navigation
python -m tools.simulate_cargo
python -m tools.simulate_motion
```

The simulation covers two synthetic packages, N/S destination selection and return. It is not a physical trial. Additional scenarios: `--scenario empty`, `--scenario unknown`, `--scenario stop`, and `--scenario timeout` (the timeout demonstration intentionally exits with code 1).

`tools.simulate_cargo` exercises the new A controllers using synthetic raw Hall/presence readings, actuator and held-cargo feedback. Its scenarios include `noise`, `empty`, `unknown`, `stop`, `stalled`, `no_feedback`, and `release_failed`; the last three intentionally fault and exit 1. Calibration bands, logical actuator targets and amber policy in this demonstration are fictitious. The real grabber type is not yet confirmed.

`python main.py` displays a safe, hardware-disabled message. `tools/probe_runtime.py` can be explicitly run on the controller to inspect firmware without configuring pins. Do not automatically upload this entire development repository.

Navigation does not require manual field dimensions or actual body-size inputs. The [event-driven navigator](docs/ADAPTIVE_NAVIGATION.md) follows symbolic junction/arrival events so the same logical route can tolerate varying segment lengths. The course tables share a layout; an arbitrary unknown topology would require additional recognition/exploration. Real sensor/steering adapters, alignment conditions and calibration remain necessary. Course body/mass limits remain mechanical design constraints.

## Course requirements

These requirements come from the supplied M2 task document and introductory lecture. Team choices and internal targets are labelled separately below. Check Moodle and demonstrator clarifications for updates.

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
| Robot runtime | Course PicoBot based on Raspberry Pi Pico W; MicroPython RP2 port | Platform confirmed from Moodle; installed firmware and required library versions need lab verification |
| Editor and board console | [Thonny](https://thonny.org/) for an initial MicroPython connection, REPL access and file transfer | Team recommendation; confirm compatibility with the supplied controller |
| Alternative editor | VS Code with the optional Python/Pylance/MicroPico recommendations in `.vscode/extensions.json`, or another preferred editor | School examples include VS Code configuration; actual board transfer/REPL must be verified |
| Version control | Git and this shared GitHub repository | Team workflow |
| Laptop-only tests | CPython 3 for hardware-independent logic, using fake hardware inputs | Optional; desktop success does not establish MicroPython or hardware compatibility |
| Command-line device access | [mpremote](https://docs.micropython.org/en/latest/reference/mpremote.html), if compatible with the supplied controller | Optional development tool, not needed for autonomous operation |

MicroPython has a smaller library and implementation differences from CPython. Use the documentation for the actual installed firmware; do not assume desktop Python packages or syntax are available on the robot. See the [official compatibility documentation](https://docs.micropython.org/en/latest/genrst/).

Moodle's **Getting Started - Software Pico** page explicitly identifies Raspberry Pi Pico W as the PicoBot's base. The linked [Cambridge Engineering example repository](https://github.com/CambridgeEngineering/PartIB-Integrated-Design-Project) contains component examples, optional VS Code/MicroPico configuration and sensor libraries. The installed firmware release, carrier revision and our actual GPIO wiring still need verification. Example pin values are not a confirmed vehicle pin map. See the [source findings and constraints](docs/CONSTRAINTS.md) before selecting drivers or changing firmware.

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

## Two-person software ownership

The allocation below is the proposed working split. Both developers implement, test and document their own modules, and jointly validate the complete robot.

| Owner | Responsibilities | Main deliverables |
| --- | --- | --- |
| **Software A: mission, cargo and integration lead** | Main state machine; pickup/delivery selection; package presence and polarity; grabber sequencing; indicators; start/stop supervision; timeouts and retries; optional traffic-light logic; integration | Mission flowchart, cargo/indicator modules, integrated program, end-to-end test evidence and operating instructions |
| **Software B: motion and navigation lead** | Motor control; line-sensor calibration; line following; junction detection and turns; ramp/load speed profiles; route-node map and paths; arrival/parking; lost-line recovery | Motion/navigation modules, route map, calibration data and navigation test evidence |

Joint hardware interfaces:

- Software B + chassis lead: wheel geometry, motor directions, sensor placement, stopping distance and ramp behaviour.
- Software A + grabber lead: pickup alignment, actuator limits, loading/unloading heights and grip/release sequence.
- Both + electronics lead: supply, isolation, pinout, signal polarity, buttons and available sensor feedback.
- Agree handover dates for a drivable chassis, usable grabber and stable wiring. Full-delivery milestones depend on these assemblies being available.

## Software structure and interfaces

The phase-1 framework currently contains:

```text
main.py               # Safe default entry point; reusable cooperative loop
mission.py            # Overall task states, bounded retries, stops and timeouts
interfaces.py         # Shared A/B method contracts and status constants
config.py             # Plan/limits; hardware pin map remains unconfigured
timing.py             # MicroPython tick timing and desktop fallback
navigation.py         # Sensor-event execution of symbolic routes; no metric map
drivers/simulated.py  # Synthetic navigation, cargo and indicator adapters
tools/simulate.py     # Desktop scenarios; no physical hardware
tools/simulate_navigation.py # Same logical route with different event spacing
tools/probe_runtime.py # Explicit runtime inspection; no GPIO/PWM setup
tests/                # Desktop behaviour and shutdown tests
docs/                 # Constraints, A checklist, interface/state diagram, status
```

Real cargo/indicator and Motion adapters are later implementation work. `EventNavigation` already implements the navigation contract over B's sensor/steering interface. Confirm the [interface draft](docs/INTERFACES.md) together before hardware integration.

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

Mission A selects destinations; navigation B determines how to reach them. Keep motor output ownership inside the motion module. Both owners use the same target identifiers, status values, stop handling and configuration.

The initial mission flow is:

```text
WAIT_FOR_START -> GO_TO_PICKUP -> INSPECT -> PICK
              -> GO_TO_DEPOT -> DROP -> choose next target
              -> next pickup, or RETURN -> DONE
```

Navigation's arrival at home includes stopping fully within the start box; a separate PARK state is not used by this framework.

Determine the inspection position from actual magnetic-sensor performance. Empty locations, uncertain polarity, lost lines, route timeouts and failed action sequences need explicit outcomes and bounded retries. Define what the available sensors can actually confirm; an actuator command alone is not proof that a package was collected.

Every active state must service stop requests. Use incremental updates and elapsed-time checks so movement, grabber actions and traffic-light waiting remain interruptible. On an unhandled error, stop motion and cancel active actions safely.

## Accelerated internal milestones

These are **team targets, not additional course deadlines**. Dates are in 2026, Europe/London. All checkboxes start unchecked; no completion is implied.

The original hardware milestones below remain unchecked. Completed framework preparation and pending physical checks are tracked separately in [PHASE1.md](docs/PHASE1.md).

### Phase 1: environment and component bring-up - by 6 November

- [ ] A: agree mission states, target/status identifiers and module interfaces with B.
- [ ] A: read magnetic-sensor values, exercise the grabber and indicators, and establish which feedback is available.
- [ ] B: verify motor direction, raw line readings, basic movement and stopping on the practice chassis.
- [ ] Both + electronics lead: confirm firmware, required libraries, pinout, isolation and programming connection.
- [ ] Both: create a shared task list and record chassis/grabber/wiring handover dates.
- [ ] A/B: agree the logical junction/station sequence and the real observations that identify branches, turns and arrival; no metric field map is required.

**Acceptance:** repeatable component checks and a documented working development connection, with start/stop behaviour demonstrated; agreed event/target contracts and a simulated logical route. Real sensor/actuator behaviour is verified on the available hardware.

### Phase 2: navigation and cargo working together - by 10 November

- [ ] B: follow a fixed practice route, detect required junctions and stop at an agreed target.
- [ ] A: run polarity classification and a bounded pickup/drop sequence on the available mechanism.
- [ ] A: connect navigation and cargo to one main state machine.
- [ ] Both: prepare the first mentor update, including the two-slide summary, Gantt chart and teamwork-session update.

**Acceptance:** both modules run from the same program; transitions, stop requests and timeouts can be demonstrated. If the grabber is not ready, record navigation and bench-test results separately.

### Phase 3: own chassis and first autonomous delivery - by 13 November

- [ ] B + chassis lead: move line following/navigation to the team's own chassis and calibrate it.
- [ ] A/B: tune real line/branch recognition, feedback turns, stopping and grabber alignment on this chassis; mechanics checks fit and package handling against course limits.
- [ ] A + grabber lead: integrate inspection, pickup, delivery selection and unloading.
- [ ] Both: complete one autonomous correct delivery with the actual mechanism, subject to hardware availability.
- [ ] Both: repeat the required line-following route five times and record results; target five consecutive successes.

**Acceptance:** own-chassis readiness for the 16 November line-following test, plus evidence of the first complete delivery when the hardware is available. List any remaining blocker and its owner.

### Phase 4: multiple deliveries and return - by 20 November

- [ ] Complete the official line-following test and first peer assessment.
- [ ] Return the practice chassis by 19 November.
- [ ] A: handle both polarities, empty pickup positions, next-package selection and return conditions.
- [ ] A + grabber lead: repeat pickup and unloading with the available range of package sizes.
- [ ] B: validate loaded turns, ramps, multiple destinations and parking inside the start box.
- [ ] Both: complete two correct deliveries and return, and begin full five-minute simulations.

**Acceptance:** end-to-end test records, a grab-test-ready mechanism and a prioritised failure list.

### Phase 5: first competition baseline - 23 to 27 November

- [ ] Complete the official grab test on 23 November.
- [ ] By 25 November, repeat the two-delivery-and-return mission and save a known working code/configuration version.
- [ ] Test north/south packages, empty locations, loaded/unloaded travel, stop requests and available table variations.
- [ ] Attend the first competition on 26 November and record observed failures.
- [ ] Add IR traffic-light behaviour when the basic mission is reliable and there is time to verify it.

**Acceptance:** a repeatable autonomous baseline, recorded five-minute runs and fixes prioritised by their effect on successful deliveries.

### Phase 6: final demonstration, competition and submission - 30 November to 7 December

- [ ] By 30 November, stabilise code/configuration, prepare the presentation and save a recoverable working version.
- [ ] Target at least four successful complete missions in five recorded trials, using a defined package scenario.
- [ ] Rehearse the ten-minute group presentation and explain software design choices and test evidence.
- [ ] Capture final wiring/mechanism photos, versions and test results before robot hand-in.
- [ ] Complete the presentation on 1 December and hand in the robot before noon on 2 December.
- [ ] Attend the final competition on 2 December.
- [ ] Check the submitted source, flowchart, mechanical/electrical documentation and parts lists against the final robot.
- [ ] Submit technical documentation and peer assessment 2 by 16:00 on 7 December.

**Acceptance:** a documented final configuration, complete submission and honest reporting of any unresolved limitation.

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

## Daily integration and test evidence

- Start with a short check-in: today's result, current blocker and required teammate/hardware support.
- Reserve approximately 30 minutes at the end of each lab day for integration on the actual robot.
- Work on small branches and review changes to shared interfaces together. Keep `main` in an understood state and record the tested revision/configuration.
- The developer using the robot owns that test session; agree hardware access and uploads so both developers know which version is running.
- Record: date, software revision, calibration/configuration, scenario, result, failure location and next action. Distinguish bench tests, desktop checks and full autonomous runs.
- Keep photos, route measurements and documentation current throughout the project. Desktop logic tests complement physical checks; all hardware-dependent behaviour needs robot testing.

## Clarifications needed before implementation

- [ ] Verify the actual PicoBot/carrier revision, installed firmware and needed support-library versions against the course's confirmed Pico W platform.
- [ ] Confirm sensor models, pin assignments, signal levels/polarity, actuator limits and available feedback.
- [ ] Resolve yellow/amber-light behaviour with a demonstrator: task page 4 says it must show whenever powered, while the scoring table on page 5 requires it off in the start area.
- [ ] Confirm the pickup/depot node map and any task-rule updates in Moodle.

## Sources

Course requirements and dates were checked against the supplied documents on 5 November 2026:

- **IDP Task M2.pdf**, M2 2026: task and constraints (pages 1-3), documentation/autonomy/competition/hand-in (page 4), scoring (page 5).
- **Integrated Design Project (IDP)_M2_5Nov2026.pdf**: practice chassis and tests (page 5), mentor deliverables (page 14), software language/IDE/connection rules (page 28).
- Moodle's Getting Started - Software Pico / Micro python, Getting your project started, and Data Sheets and Useful Links pages; [official course examples](https://github.com/CambridgeEngineering/PartIB-Integrated-Design-Project).

The source PDFs are course materials held outside this repository. Consult Moodle for the authoritative copies and clarifications.

Tool references: [Thonny](https://thonny.org/), [Thonny MicroPython guide](https://github.com/thonny/thonny/wiki/MicroPython), [MicroPython documentation](https://docs.micropython.org/), [CPython differences](https://docs.micropython.org/en/latest/genrst/) and [mpremote](https://docs.micropython.org/en/latest/reference/mpremote.html). Tool recommendations and the internal plan are team proposals rather than course mandates.
