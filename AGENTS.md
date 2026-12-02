# Project working rules

## Documentation and scope

- Write project documentation, development notes and code comments in English.
- Track overall software progress in `docs/STATUS.md`. Describe work by subsystem and verification result.
- Read `docs/STATUS.md`, `docs/CONSTRAINTS.md` and `docs/INTERFACES.md` before changing behaviour.
- Keep changes local until the user explicitly requests a remote update. Do not push, open PRs or change GitHub settings as part of local development.

## Runtime and hardware

- Robot-facing modules must use portable MicroPython syntax and supported libraries. Keep CPython-only tooling under `tools/` and `tests/`.
- Do not guess a controller revision, firmware, pin map, sensor API, actuator limit or motor polarity. The supplied board/support libraries must be checked first.
- Importing modules and running the repository-root `main.py` must leave hardware disabled. The separate line-test board entry requires verified hardware configuration and explicit enablement.
- Keep hardware operations behind the interfaces; motion owns drive outputs. Hardware adapters must return promptly so stop requests can be serviced.
- Stop is latched for the current mission. No automatic restart after STOPPED or FAULT.
- Timeouts and uncertain readings must have bounded outcomes. Use clock differences compatible with MicroPython tick wraparound.
- Read `docs/ADAPTIVE_NAVIGATION.md` before changing navigation. Use line/junction/alignment observations and symbolic routes, without mandatory metric maps or actual vehicle dimensions.
- Course size/mass limits remain mechanical constraints, not runtime dimensions. Do not reintroduce a required field-survey/profile gate.
- A successful navigation/turn/arrival requires observable feedback; elapsed time may trigger an error but must not fabricate arrival. Keep actual sensor/actuator calibration and real hardware tests separate from synthetic observations.
- Keep course requirements distinct from provisional team choices. Do not silently resolve unclear rules, including the amber-light start-area conflict.

## Verification and records

- After validating Competition runtime changes, upload the current mission to the connected Pico, verify the installed files and confirm the GP22 standby prompt. The operator starts vehicle tests by pressing the button.
- If a Competition upload needs more flash, the operator authorizes removing the oldest on-board Competition recovery copies as needed. Verify every file against its local backup before removing a copy.
- For a local change, run the smallest check covering the affected behaviour. Use the full test suite or mission simulation when a change spans subsystems or the operator requests it.
- Add focused checks for changed mission behaviour and fault/stop paths. Do not claim simulation establishes physical or firmware compatibility.
- Record the result and next steps in `docs/STATUS.md`; leave hardware checkboxes unchecked until physical evidence exists.
- Do not commit credentials, local serial-device identifiers, downloaded course PDFs or personal data. Keep machine-specific details under ignored `local/` if needed.
