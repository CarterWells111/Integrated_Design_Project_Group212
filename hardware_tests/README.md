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
- `test_servo.py` loops at module scope: never import it from
  mission code.
- Do not upload the whole repository to the board.

## Powered line test and unloading replay

The powered scripts read front-left, front-right, side-left and side-right on
GP20, GP19, GP21 and GP18. The current vehicle uses a left motor forward sign
of +1 for these two scripts. Verify the motor response on the chassis before a
track run.

| Command | Generated script | Start position |
| --- | --- | --- |
| `python -m tools.build_line_test_upload --slow` | `local/line_test_slow_single/slow_line_drive.py` | Start line with only the two front sensors high |
| `python -m tools.build_line_test_upload --unload` | `local/line_test_unload_single/unload_return_test.py` | Return straight before the first right-side line, with both front sensors high and the right sensor low |

Run the generated script on the Pico and enter `start`. Press Ctrl+C to stop.
Both scripts count the second right-side line before turning toward unloading.
The full route follows the line for one second after the count. The unloading
replay follows for 0.7 seconds. Both pause for 150 ms and turn in place. After
unloading, the two front sensors guide the exit from the U-turn and the return
to the start. At the finish, the controller first observes both side sensors
high, then stops after confirming both front sensors and the right side sensor
high with the left side sensor low.

For a motor pulse check, use `python -m tools.build_line_test_upload --motor`
to generate `local/line_test_motor_single/motor_line_test.py`. With the wheels
raised, use `p` to apply the latest displayed wheel command for 150 ms at up to
20 percent PWM. Use `s` to sample again while stationary.

## Four-sensor hand-push check

Run `python -m tools.build_line_test_upload --manual` to generate `local/line_test_manual_single/manual_push.py`. Copy that file to the Pico file system root and run it in Thonny to enter the four GPIOs at the prompts. The REPL also supports starting it directly with the GPIO tuple below.

```python
import manual_push
manual_push.run((front_gpio, rear_gpio, left_gpio, right_gpio))
```

Replace the four names with the verified GPIO numbers. The digital presets assume white reads `1` and black reads `0`. Check the printed patterns against the track. Output gives vehicle-relative wheel commands in `[-1, 1]`, with positive values for forward wheel rotation. The Pico only configures the four sensor pins as inputs.

Place the car inside the start box facing right in the track diagram and enter `start`. Press Enter to sample a stopped car, or enter `m` while moving it. Follow the printed action in small steps and sample again. `STOP / HOLD` means hold position and resample. For a pivot, sample during rotation before entering `left`, `right` or `uturn` at the observed exit. Enter `rack` or `loading` at the aligned station, `approach` during the aligned return into the box, and `home` once the entire car is inside and stopped. Repeat the label while holding the pose to supply consecutive confirmations. Enter `q` to stop.

The check advances the controller clock by 20 ms per step and uses provisional digital patterns and wheel settings. Operator entries supply motion and position evidence, so the check validates control decisions from observed line readings without measuring real motor timing or autonomous feedback.
