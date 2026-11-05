# Integrated Design Project - Group 12

Cambridge Engineering IDP, Michaelmas 2, 2026. We are building an autonomous guided vehicle (AGV) that collects packages, identifies their magnetic polarity and delivers them to the correct storage locations.

The team currently has **two software developers**. This README records the course requirements, our proposed development setup, responsibilities and accelerated milestones.

**Current status:** documentation and planning. The modules below are proposed; robot functionality has not yet been verified in this repository. Check off tasks only after collecting the stated evidence.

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
| Robot runtime | The course-supplied MicroPython firmware and hardware support libraries | Language is mandatory; exact firmware and library versions need lab verification |
| Editor and board console | [Thonny](https://thonny.org/) for an initial MicroPython connection, REPL access and file transfer | Team recommendation; confirm compatibility with the supplied controller |
| Alternative editor | VS Code or another preferred editor, with a verified board-transfer/REPL workflow | Optional |
| Version control | Git and this shared GitHub repository | Team workflow |
| Laptop-only tests | CPython 3 for hardware-independent logic, using fake hardware inputs | Optional; desktop success does not establish MicroPython or hardware compatibility |
| Command-line device access | [mpremote](https://docs.micropython.org/en/latest/reference/mpremote.html), if compatible with the supplied controller | Optional development tool, not needed for autonomous operation |

MicroPython has a smaller library and implementation differences from CPython. Use the documentation for the actual installed firmware; do not assume desktop Python packages or syntax are available on the robot. See the [official compatibility documentation](https://docs.micropython.org/en/latest/genrst/).

The supplied documents do **not** establish an exact firmware release, controller revision, GPIO map, sensor API, IDE version or third-party dependency list. Confirm these from the hardware, Moodle specifications and course examples before selecting drivers or changing firmware.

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

## Proposed software structure and interfaces

This is a proposed layout, not a list of files already implemented:

```text
main.py          # Startup, shared stop handling and cooperative control loop
mission.py       # Overall task states and next-task selection
cargo.py         # Package inspection and non-blocking grabber sequences
indicators.py    # Polarity and operating-light behaviour
navigation.py    # Target-to-target routes, node tracking and arrival
motion.py        # Line following, turns, motor commands and recovery
config.py        # Confirmed pin assignments, calibration and tuning values
drivers/         # Hardware-specific adapters and required support code
tests/           # Pure-logic checks and explicit hardware test routines
docs/            # Wiring, route map, flowcharts and test records
```

Agree these contracts before parallel development; the names below are proposed APIs:

| Interface | Contract |
| --- | --- |
| `nav.start(target)` | Begin one route to an agreed target identifier while navigation is idle. |
| `nav.update()` | Advance navigation without waiting for the entire journey; return `RUNNING`, `ARRIVED` or `ERROR`. |
| `nav.stop()` | Command zero drive output and cancel the active route. |
| `cargo.inspect()` | Return `EMPTY`, `N`, `S` or `UNKNOWN`, using confirmed sensing capabilities. |
| `cargo.start(action)` | Begin an agreed `PICK` or `DROP` sequence while the grabber is idle. |
| `cargo.update()` | Advance the sequence and return `RUNNING`, `DONE` or `ERROR` according to documented completion conditions. |
| `cargo.stop()` | Cancel the sequence and place the actuator in its mechanically agreed safe state. |

Mission A selects destinations; navigation B determines how to reach them. Keep motor output ownership inside the motion module. Both owners use the same target identifiers, status values, stop handling and configuration.

The initial mission flow is:

```text
WAIT_FOR_START -> GO_TO_PICKUP -> INSPECT -> PICK
              -> GO_TO_DEPOT -> DROP -> SELECT_NEXT
              -> next pickup, or RETURN -> PARK -> DONE
```

Determine the inspection position from actual magnetic-sensor performance. Empty locations, uncertain polarity, lost lines, route timeouts and failed action sequences need explicit outcomes and bounded retries. Define what the available sensors can actually confirm; an actuator command alone is not proof that a package was collected.

Every active state must service stop requests. Use incremental updates and elapsed-time checks so movement, grabber actions and traffic-light waiting remain interruptible. On an unhandled error, stop motion and cancel active actions safely.

## Accelerated internal milestones

These are **team targets, not additional course deadlines**. Dates are in 2026, Europe/London. All checkboxes start unchecked; no completion is implied.

### Phase 1: environment and component bring-up - by 6 November

- [ ] A: agree mission states, target/status identifiers and module interfaces with B.
- [ ] A: read magnetic-sensor values, exercise the grabber and indicators, and establish which feedback is available.
- [ ] B: verify motor direction, raw line readings, basic movement and stopping on the practice chassis.
- [ ] Both + electronics lead: confirm firmware, required libraries, pinout, isolation and programming connection.
- [ ] Both: create a shared task list and record chassis/grabber/wiring handover dates.

**Acceptance:** repeatable component checks and a documented working development connection, with start/stop behaviour demonstrated.

### Phase 2: navigation and cargo working together - by 10 November

- [ ] B: follow a fixed practice route, detect required junctions and stop at an agreed target.
- [ ] A: run polarity classification and a bounded pickup/drop sequence on the available mechanism.
- [ ] A: connect navigation and cargo to one main state machine.
- [ ] Both: prepare the first mentor update, including the two-slide summary, Gantt chart and teamwork-session update.

**Acceptance:** both modules run from the same program; transitions, stop requests and timeouts can be demonstrated. If the grabber is not ready, record navigation and bench-test results separately.

### Phase 3: own chassis and first autonomous delivery - by 13 November

- [ ] B + chassis lead: move line following/navigation to the team's own chassis and calibrate it.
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

- [ ] Confirm controller model/revision, installed firmware and supplied support-library versions.
- [ ] Confirm sensor models, pin assignments, signal levels/polarity, actuator limits and available feedback.
- [ ] Resolve yellow/amber-light behaviour with a demonstrator: task page 4 says it must show whenever powered, while the scoring table on page 5 requires it off in the start area.
- [ ] Confirm the pickup/depot node map and any task-rule updates in Moodle.

## Sources

Course requirements and dates were checked against the supplied documents on 5 November 2026:

- **IDP Task M2.pdf**, M2 2026: task and constraints (pages 1-3), documentation/autonomy/competition/hand-in (page 4), scoring (page 5).
- **Integrated Design Project (IDP)_M2_5Nov2026.pdf**: practice chassis and tests (page 5), mentor deliverables (page 14), software language/IDE/connection rules (page 28).

The source PDFs are course materials held outside this repository. Consult Moodle for the authoritative copies and clarifications.

Tool references: [Thonny](https://thonny.org/), [Thonny MicroPython guide](https://github.com/thonny/thonny/wiki/MicroPython), [MicroPython documentation](https://docs.micropython.org/), [CPython differences](https://docs.micropython.org/en/latest/genrst/) and [mpremote](https://docs.micropython.org/en/latest/reference/mpremote.html). Tool recommendations and the internal plan are team proposals rather than course mandates.
