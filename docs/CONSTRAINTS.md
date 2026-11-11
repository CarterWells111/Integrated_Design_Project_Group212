# Software constraints and evidence

Course sources checked on 5 November 2026. Hardware bench evidence added on 11 November 2026.

## Confirmed course/platform facts

| Fact | Evidence | Consequence |
| --- | --- | --- |
| Robot software uses MicroPython; IDE is selectable | Introductory lecture, page 28 | Use the board runtime; VS Code and Thonny are editor/connection choices |
| The PicoBot uses a Raspberry Pi Pico 2 (RP2350) running MicroPython v1.29.0, build `RPI_PICO2` | Controller REPL on 11 November 2026 and PicoBot - Getting Started | Use the installed Pico 2 firmware as the baseline for board tests. |
| Course examples are published by Cambridge Engineering | Moodle, Getting your project started, linking to the upstream repository below | Use the examples to understand interfaces and lab bring-up |
| No incoming data or physical assistance after start | M2 task, page 4 | The deployed mission must run independently of a host computer |
| N packages go left, S packages right, viewed facing the traffic lights | M2 task, page 1 | Preserve pickup/deck context when selecting one of the depots |
| Red indicates N and green indicates S | M2 task, page 1 | Indicator adapter uses classified polarity |
| Controller I/O needs the specified isolation; LED drive needs an optical-isolator interface | M2 task, pages 3-4 | A code example does not replace the electronics design |
| Program must have an exit and an accessible start/stop button | Introductory lecture page 28; M2 task page 3 | Check stop in every running state; validate the physical stop circuit separately |

The magnetic sensor needs calibrated polarity and presence logic. A field near its neutral value does not, by itself, prove a pickup bay is empty.

The bench confirmed motor 4 on the left wheel (DIR GP7, PWM GP6) and motor 3 on the right wheel (DIR GP4, PWM GP5). The vehicle forward signs are left `-1` and right `+1`, relative to the motor driver's `Forward()` convention of DIR 0. The motor example uses 1 kHz PWM. Drift, speed versus duty and stopping distance still need measurements. [Bench evidence](STATUS.md#hardware-evidence-bench-11-november-2026)

## Mechanical limits and adaptive navigation

Task page 3 supplies body limits (200 mm length, 180 mm width with the grabbing-mechanism exception), 1000 g maximum mass and an 800 g preferred target. Task page 2 gives approximately 50 +/- 10 mm package sides; task page 1 limits transport lift to 30 mm. These are course design limits.

The user explicitly wants navigation code to adapt without manual dimensions. Use sensor events and symbolic route context as described in [ADAPTIVE_NAVIGATION.md](ADAPTIVE_NAVIGATION.md). `config.COURSE_LIMITS` records design limits only; no metric map, physical profile or actual body dimensions are required by the software. Mechanical fit, sensor/actuator behaviour and stopping still require real validation.

## Upstream evidence relevant to bring-up

Upstream: [CambridgeEngineering/PartIB-Integrated-Design-Project](https://github.com/CambridgeEngineering/PartIB-Integrated-Design-Project).

PR #6 copied the course's component scripts and supporting libraries into `hardware_tests/` for individual checks on the Pico. The `tests/` directory runs on a desktop, and the 16 November route has a separate upload allowlist. [Bench test guide](../hardware_tests/README.md)

- `sw/.vscode/extensions.json` recommends Python, Pylance and the MicroPico extension identified by `paulober.pico-w-go` (among its recommendations). This project shares optional recommendations only; it does not install extensions or automatically synchronise to a board.
- `sw/test_motor.py` shows direction plus PWM control and initial zero duty. `sw/test_linear_actuator.py` demonstrates the same interface pattern for an actuator.
- `sw/test_input.py`, `sw/test_led.py` and `sw/test_button_LED.py` demonstrate individual inputs/outputs. Their GPIO numbers are example connections, not the confirmed wiring of our vehicle.
- `sw/test_servo.py` instantiates an output and enters a repeating demonstration at module scope. `sw/test_button_LED.py` also loops at module scope. Do not import those scripts into the mission as libraries.
- The upstream `sw/main.py` currently imports `test_led_pwm`, while the inspected file list contains `test_pwm.py`. Check individual example entry points rather than assuming the whole upstream main program runs unchanged.
- Sensor libraries include `VL53L0X`, `DFRobot_TMF8x01` and the upstream-spelled `VNCL4010`. Select only libraries needed by the actual fitted components, and preserve their respective licences if copied.
- Older colour/RFID/QR examples in the upstream repository do not change the M2 magnetic-classification task.

Moodle's data-sheet folder lists DRV5055-Q1 Hall-sensor information, TSOP4838 IR receiver information and several distance/proximity sensors. Confirm fitted parts and actual circuits before choosing drivers or conversion rules.

## Team architecture rules

- The mission owns *what to do next*. Navigation owns routes and arrival; motion owns drive outputs. Cargo owns sensing and manipulator actions.
- All adapter calls are non-blocking/bounded. Do not copy long `sleep()` demonstrations or unlimited loops into adapter methods.
- The repository-root `main.py` and module imports leave hardware disabled. The separate [line-test board entry](../line_test_1116/README.md) requires explicit, verified hardware configuration.
- A stop request takes priority over start, cancels active work and latches STOPPED. FAULT also latches. Resume requires a deliberate new mission after checking robot/package state.
- Attempt navigation, cargo and indicator shutdown independently. A failed stop call is reported as FAULT; software cannot prove the physical output stopped.
- Retry uncertain magnetic readings a bounded number of times, then skip that pickup. Invalid protocol values or adapter errors cause FAULT.
- Timeouts use clock differences, including MicroPython tick wraparound. Set timer limits below half of the board's tick period and verify them on the installed firmware.
- The provisional default guards are 15 s per navigation leg, 5 s per cargo action, three inspection attempts at 100 ms spacing and a 300 s mission guard. They are uncalibrated team values, not course-prescribed actuator settings or the official competition clock.
- Test scenarios use synthetic lower/upper locations. They do not establish the actual bay/deck mapping, route geometry, line algorithm or scoring.
- Use line feedback, stable junction observations and station-alignment events to advance routes. Timeouts only cause errors; they cannot act as arrival signals.
- The real Motion adapter must justify branch recognition, turn completion and target alignment using available sensors. A supplied synthetic marker is not proof the hardware can identify that station.
- Symbolic locations include an agreed arrival direction. After interrupted travel, re-establish a known location/direction rather than reusing stale route progress.
- `delivery_count` counts completed software drop sequences. Physical delivery and official points require physical/judge verification.

## Unresolved before real adapters

- Course support file compatibility, PicoBot carrier revision and the board connection workflow.
- Remaining wiring, signal levels and polarity, sensor models, and pin assignments for line inputs, buttons and indicators.
- Hall baseline, north/south sign, deadband, working distance and independent package-presence method.
- Grabber type, safe actuator limits, completion/limit feedback and a safe stop policy while holding cargo.
- Amber-light policy: the task's powered indication and start-area-off wording conflict. Obtain a demonstrator clarification before implementing the physical policy.
- Symbolic route topology and level-specific depot selection. Verify sensor-based arrival, alignment and full parking in the start box.
- Line/background readings, branch observability, turn/reacquisition feedback, Hall/presence classification, grabber operation and stop response. Geometry measurements may help mechanics but are not a software startup prerequisite.

## References

- Supplied `IDP Task M2.pdf`, pages 1, 3-5, and `Integrated Design Project (IDP)_M2_5Nov2026.pdf`, pages 5, 14 and 28.
- Moodle pages: Getting Started - Software Pico; Getting Started - Micro python; Getting your project started; Data Sheets and Useful Links. Personal account/session details are not recorded here.
- [RP2 quick reference](https://docs.micropython.org/en/latest/rp2/quickref.html): GPIO, ADC, PWM, I2C and serial REPL APIs. Its `latest` page is development documentation, not evidence of the installed firmware.
- [MicroPython timing](https://docs.micropython.org/en/latest/library/time.html): `ticks_ms()` and `ticks_diff()` semantics.
