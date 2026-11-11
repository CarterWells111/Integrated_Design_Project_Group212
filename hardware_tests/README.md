# Hardware tests (Pico)

Single-component test scripts and sensor libraries copied from the course example
repository's `sw/` folder
([CambridgeEngineering/PartIB-Integrated-Design-Project](https://github.com/CambridgeEngineering/PartIB-Integrated-Design-Project),
commit `5690cc7`). The upstream `sw/main.py` was left out (it imports a missing `test_led_pwm`). Its VS Code
settings now live in the repository's `.vscode/settings.json`.

These scripts run **on the Pico** and move real hardware. They are separate from the
desktop tests in `tests/`, which use synthetic readings and must not be uploaded.

- Copy the test script you need to the board root. Sensor tests import
  `libs.<name>...`, so also copy the matching `libs/<name>/` folder to `/libs/` on the
  board, keeping the same path. Pin/PWM-only tests need no libs.
- Do not copy the repository's `main.py` to the board unless you intend it to run:
  the Pico runs `main.py` automatically at power-up.
- GPIO numbers in the scripts are example connections, not our confirmed pin map.
- `test_servo.py` and `test_button_LED.py` loop at module scope: never import them from
  mission code.
- Do not upload the whole repository to the board.
