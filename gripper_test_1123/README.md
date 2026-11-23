# Gripper integration for 23 November

The copied `slow_line_drive.py` is the unchanged `pivot-route-v19` reference.
`slow_line_drive_gripper.py` is the new standalone route with a startup opening
and two timed servo actions at the bays. The wheels, route settings, branch
counts, steering and manoeuvres otherwise follow the reference.

## Calibrate the servo first

Upload only `servo_manual_test.py` and run it on the Pico. This file never drives
the wheels. Servo 1 uses GP15; `run(13)` selects Servo 2. Start with the servo
unloaded. The first command moves directly because the three-wire servo has no
position feedback. There is no automatic sweep and no preset open/closed angle.

At the `servo>` prompt:

```text
a 135
lim 120 150
a 137
r
off
q
```

These are example bench commands, not calibrated gripper settings. Choose a safe
range for the actual mechanism, move in small increments and record the open and
closed angles. `off`, `q` and Ctrl+C stop PWM; the servo then stops actively
holding position. Do not use them to support an unattended package.

## Configure and run the integrated route

The user's angle test on 20 November 2026 established an open angle of 260
degrees and a closed angle of 270 degrees. These are configured as
`GRIPPER_OPEN_DEG = 260` and `GRIPPER_CLOSED_DEG = 270` in
`slow_line_drive_gripper.py`. The program refuses to initialise hardware if
either setting is unset or invalid, or if the angles are equal.
`GRIPPER_GPIO = 15` selects the same Servo 1 connector as the bench test.

Upload only this integrated file. It includes its own timing and motor support;
do not upload the entire folder. Place the car at the normal start position.
Run the file and type `start` in the console. It commands the open angle of
260 degrees and holds both wheels stopped for three seconds before departure.
The open command is sent on every start because there is no position feedback.
GP22 remains a stop button while opening or driving; Ctrl+C also stops the car.
Type `q` at the start prompt to quit. Another run requires another `start`.

At the confirmed pickup line end, it commands the closed angle once and keeps
both wheels at zero for 3,000 ms. It then starts the original reverse and
180-degree turnaround. At the end of the existing dropoff forward approach, it
commands the open angle once, keeps both wheels stopped for 3,000 ms, then
starts the original reverse exit. The original manoeuvre pauses and deadlines
start after each wait. The stop button remains serviced during both waits.

The three seconds are a movement allowance, not proof that a package was gripped
or released. The program has no grip feedback or delivery verification. The last
servo PWM command remains active through transport and stopping so stopping the
wheels does not automatically release a package. Verify the chosen angles and
holding behaviour on the assembled mechanism before a loaded route test.

## Tilt servo (23 November)

The tilt servo is on J36 = Servo 2 (GP13); open/close stays on J35 = Servo 1 (GP15).
This was found by moving GP13 between 0 and 15 degrees. 0 degrees is tilted up and
15 degrees is down; 0..15 is the allowed range (`TILT_CARRY_DEG = 0`,
`TILT_DOWN_DEG = 15`). Start commands open and tilt down. Within the 3,000 ms pickup
stop the gripper closes, then tilts up to carry after `TILT_STEP_MS` (1,500 ms).
Within the dropoff stop it tilts down, then opens after 1,500 ms. Wheel timing is
unchanged. The loading bay approach has no right-hand offset yet.

## Desktop checks

```text
python -B -m unittest discover -s tests -p test_gripper_route_1123.py -v
python -B -m unittest discover -s tests -p test_gripper_servo_manual.py -v
```

The route replay compares wheel commands with the original full route after
accounting for the two three-second stops. Additional checks cover the startup
opening and interrupted waits, servo command errors, angle validation and clock
wraparound. The servo-only tests use fake PWM. No physical grip or loaded route
is established by these checks.
