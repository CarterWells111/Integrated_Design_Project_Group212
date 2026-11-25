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

## Servo check (Grab Test, 23 November)

`test_servo_feedback.py` drives the DSS-M15S servo (PicoBot - Getting Started
p.19-21) from an interactive prompt. No libs are needed.

Wiring: the 3-pin plug goes to the Servo 1 connector (GP15; GP13 for Servo 2).
Match the connector marking `1: Control, 2: +V, 3: -V`, with orange on pin 1, red
on pin 2 and brown on pin 3. A reversed plug does not move the servo. The 6V5 servo
rail needs the 12 V external supply switched on.

The supplied servo has only the 3-pin plug. The fourth analogue feedback wire listed
on p.19 is missing, so the script defaults to `FEEDBACK_GPIO = None`. The feedback
commands `r`, `w`, `cal`, `g` and `h` then report that no feedback wire is
configured.

```python
import test_servo_feedback as t
t.run()          # or t.run(signal_gpio=13)
```

1. With only the horn fitted, enter `a 135` first. Without feedback, the first move
   goes straight to the commanded angle, so start at the centre.
2. Step through `a 45`, `a 225`, `a 0` and `a 270`, and compare each horn position
   with the command. A cross horn has arms 90 degrees apart, so 45 and 225 should
   each land one arm away from the 135 position. If an end stop is reached early,
   set a narrower range with `lim <lo> <hi>`.
3. With the servo on the mechanism, approach a block with `a` in 2-3 degree steps.
   Stop at first contact, note the angle and back off 2 degrees. Never command an
   angle past the block. Without feedback the script cannot detect the stall, and the
   servo keeps drawing stall current (1.4 A at 6 V, p.20).
4. Enter `off` or `q` to release the servo. Ctrl+C also releases it.

Record the angles, safe range and grip angle under Hardware evidence in
`docs/STATUS.md`. Mission grip and holding evidence (see `docs/CARGO.md`) needs a
separate signal, such as a microswitch or a distance sensor.

For a 4-wire servo, first check with a meter that the feedback wire stays within
0-3.3 V. Then connect it through a 1 kOhm series resistor to header pin 31 (GP26,
ADC0) and run `t.run(feedback_gpio=26)`. `r` and `w` read the voltage, `cal` fits
voltage against angle and prints a `CAL_FIT` line to keep in the script, and `g`
stops at contact and holds a 4 degree squeeze.

## Powered line test and unloading replay

The powered scripts read front-left, front-right, side-left and side-right on
GP20, GP19, GP21 and GP18. The current vehicle uses a left motor forward sign
of +1 for these two scripts. Verify the motor response on the chassis before a
track run.

| Command | Generated script | Start position |
| --- | --- | --- |
| `python -m tools.build_line_test_upload --slow` | `local/line_test_slow_single/slow_line_drive.py` | Start line with only the two front sensors high |
| `python -m tools.build_line_test_upload --unload` | `local/line_test_unload_single/unload_return_test.py` | Main line just past the loading bay, facing the dropoff bays, with both front sensors high |

Copy the generated script to the Pico as `main.py`. It waits for the GP22 push button
(other lug to GND): press and release to start, press while driving to stop. Every turn
is a pivot in place. Bays are left by reversing straight onto the main line and
pivoting left, and the robot drives forward `DROPOFF_FORWARD_MS` into the dropoff bay.
Set `LOADING_BAY` and `DROPOFF_BAY` in `slow_line_drive.py` before building. At the
finish, the controller first observes both side sensors high, then stops after
confirming both front sensors and the right side sensor high with the left side
sensor low.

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
