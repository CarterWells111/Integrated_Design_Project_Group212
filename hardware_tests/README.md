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

## Four-sensor hand-push check

Run `python -m tools.build_line_test_upload --manual` to generate `local/line_test_manual_single/manual_push.py`. Copy that file to the Pico file system root and run it in Thonny to enter the four GPIOs at the prompts. The REPL also supports starting it directly with the GPIO tuple below.

```python
import manual_push
manual_push.run((front_gpio, rear_gpio, left_gpio, right_gpio))
```

Replace the four names with the verified GPIO numbers. The digital presets assume white reads `1` and black reads `0`. Check the printed patterns against the track. Output gives vehicle-relative wheel commands in `[-1, 1]`, with positive values for forward wheel rotation. The Pico only configures the four sensor pins as inputs.

Place the car inside the start box facing right in the track diagram and enter `start`. Press Enter to sample a stopped car, or enter `m` while moving it. Follow the printed action in small steps and sample again. `STOP / HOLD` means hold position and resample. For a pivot, sample during rotation before entering `left`, `right` or `uturn` at the observed exit. Enter `rack` or `loading` at the aligned station, `approach` during the aligned return into the box, and `home` once the entire car is inside and stopped. Repeat the label while holding the pose to supply consecutive confirmations. Enter `q` to stop.

The check advances the controller clock by 20 ms per step and uses provisional digital patterns and wheel settings. Operator entries supply motion and position evidence, so the check validates control decisions from observed line readings without measuring real motor timing or autonomous feedback.
