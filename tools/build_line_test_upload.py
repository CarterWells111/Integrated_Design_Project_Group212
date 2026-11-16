"""Stage the board files for the 16 November line test."""

import argparse
import ast
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUTPUT = REPO_ROOT / "local" / "line_test_1116_upload"
MANUAL_OUTPUT = REPO_ROOT / "local" / "line_test_manual_single"
MOTOR_OUTPUT = REPO_ROOT / "local" / "line_test_motor_single"
SLOW_OUTPUT = REPO_ROOT / "local" / "line_test_slow_single"
UNLOAD_OUTPUT = REPO_ROOT / "local" / "line_test_unload_single"
UPLOAD_FILES = (
    ("line_test_1116/board_main.py", "main.py"),
    ("runtime.py", "runtime.py"),
    ("interfaces.py", "interfaces.py"),
    ("timing.py", "timing.py"),
    ("navigation.py", "navigation.py"),
    ("motion.py", "motion.py"),
    ("indicators.py", "indicators.py"),
    ("drivers/__init__.py", "drivers/__init__.py"),
    ("drivers/motion_ports.py", "drivers/motion_ports.py"),
    ("drivers/ports.py", "drivers/ports.py"),
    ("line_test_1116/__init__.py", "line_test_1116/__init__.py"),
    ("line_test_1116/route.py", "line_test_1116/route.py"),
    ("line_test_1116/runner.py", "line_test_1116/runner.py"),
    ("line_test_1116/track_motion.py", "line_test_1116/track_motion.py"),
)
MANUAL_SOURCES = (
    ("interfaces.py", {"RUNNING", "ARRIVED", "DONE", "ERROR"}),
    ("drivers/motion_ports.py", {"_with_line_readings", "DigitalMotionInputs"}),
    ("motion.py", {"_finite", "FourSensorCalibration", "SpeedProfile", "_line_pattern", "LineMotion"}),
    ("navigation.py", None),
    ("line_test_1116/route.py", None),
    ("line_test_1116/runner.py", None),
    ("line_test_1116/track_motion.py", None),
    ("runtime.py", None),
    ("hardware_tests/manual_push.py", None),
)


def build_manual(output, *, motors=False, continuous=False, unload=False):
    """Bundle the shared controller sources into one MicroPython script."""
    continuous = continuous or unload
    sections = ['"""Generated Pico line test. Rebuild from the repository sources."""']
    sources = MANUAL_SOURCES
    if continuous:
        sources = (
            ("hardware_tests/slow_line_drive.py", None),
            ("timing.py", None),
        )
        sections.append("import time")
    if motors or continuous:
        sources += (
            ("drivers/motion_ports.py", {"DirectionPwmMotor", "DifferentialDrive"}),
            ("line_test_1116/line_test_hardware.example.py", {"DRIVE_MOTORS", "DRIVE_PWM_HZ", "build_drive"}),
        )
    for path, names in sources:
        source = (REPO_ROOT / path).read_text(encoding="utf-8")
        sections.append("# " + path)
        for node in ast.parse(source).body:
            if isinstance(node, (ast.Import, ast.ImportFrom, ast.Expr)):
                continue
            name = node.targets[0].id if isinstance(node, ast.Assign) else getattr(node, "name", None)
            if names is None or name in names:
                sections.append(ast.get_source_segment(source, node))
        if path == "runtime.py":
            sections.append("run_mission = run")
    if continuous:
        sections.append('if __name__ == "__main__":\n'
                        '    from machine import Pin, PWM\n'
                        '    # Start button: one lug to GP22 (header pin 29), the other to GND (pin 28).\n'
                        '    button = Pin(22, Pin.IN, Pin.PULL_UP)\n\n'
                        '    class ButtonStop(Exception):\n'
                        '        pass\n\n'
                        '    class ButtonStopClock(SystemClock):\n'
                        '        def sleep_ms(self, duration):\n'
                        '            if not button.value():\n'
                        '                raise ButtonStop  # a press while running stops the motors\n'
                        '            time.sleep_ms(duration)\n\n'
                        '    def wait_for_release():\n'
                        '        while not button.value():\n'
                        '            time.sleep_ms(10)\n'
                        '        time.sleep_ms(50)  # let the contacts settle\n\n'
                        '    pins = tuple(Pin(gpio, Pin.IN) for gpio in SENSOR_GPIOS)\n'
                        '    left_dir, left_pwm, _ = DRIVE_MOTORS[0]\n'
                        '    motors = ((left_dir, left_pwm, POWERED_LEFT_FORWARD_SIGN), DRIVE_MOTORS[1])\n'
                        '    drive = build_drive(Pin, PWM, motor_config=motors)\n'
                        '    try:\n'
                        '        while True:\n'
                        '            print("Press the button to start")\n'
                        '            while button.value():\n'
                        '                time.sleep_ms(10)\n'
                        '            # Start on release so the start press is not read as a stop press.\n'
                        '            wait_for_release()\n'
                        '            try:\n'
                        f'                print(run_slow_line(pins, drive, ButtonStopClock(), start_on_return={unload}))\n'
                        '            except ButtonStop:\n'
                        '                drive.stop()\n'
                        '                print("Stopped by button")\n'
                        '                wait_for_release()\n'
                        '    except KeyboardInterrupt:\n'
                        '        drive.stop()\n'
                        '        print("Stopped")')
    elif motors:
        sections.append('def run_motor_test():\n'
                        '    from machine import Pin, PWM\n'
                        '    from time import sleep_ms\n'
                        '    drive = build_drive(Pin, PWM)\n'
                        '    try:\n'
                        '        return run((20, 19, 21, 18),\n'
                        '                   pulse=lambda left, right: _pulse_drive(drive, sleep_ms, left, right))\n'
                        '    finally:\n'
                        '        drive.stop()\n\n'
                        'if __name__ == "__main__":\n'
                        '    run_motor_test()')
    else:
        sections.append('if __name__ == "__main__":\n'
                        '    run(tuple(int(input(side + " GPIO: "))\n'
                        '              for side in ("Front", "Rear", "Left", "Right")))')
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    filename = "unload_return_test.py" if unload else "slow_line_drive.py" if continuous else "motor_line_test.py" if motors else "manual_push.py"
    with (output / filename).open("x", encoding="utf-8") as script:
        script.write("\n\n".join(sections) + "\n")
    return output


def build_upload(output=DEFAULT_OUTPUT, *, files=UPLOAD_FILES):
    """Copy the approved files into a new or empty directory."""
    output = Path(output)
    contents = [(destination, (REPO_ROOT / source).read_bytes())
                for source, destination in files]
    if output.is_symlink() or (output.exists() and not output.is_dir()):
        raise ValueError(f"Output must be a directory: {output}")
    output.mkdir(parents=True, exist_ok=True)
    if any(output.iterdir()):
        raise ValueError(f"Output directory is not empty: {output}")

    for destination, data in contents:
        path = output / destination
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("xb") as staged:
            staged.write(data)
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--manual", action="store_true", help="stage the REPL hand-push program")
    mode.add_argument("--motor", action="store_true", help="stage the REPL motor pulse check")
    mode.add_argument("--slow", action="store_true", help="stage continuous low-duty line following")
    mode.add_argument("--unload", action="store_true", help="stage the unloading and return test")
    parser.add_argument("--output", type=Path, help="new or empty output directory")
    args = parser.parse_args()
    destination = args.output or (UNLOAD_OUTPUT if args.unload else SLOW_OUTPUT if args.slow else MOTOR_OUTPUT if args.motor
                                  else MANUAL_OUTPUT if args.manual else DEFAULT_OUTPUT)
    try:
        output = (build_manual(destination, motors=args.motor, continuous=args.slow, unload=args.unload)
                  if args.manual or args.motor or args.slow or args.unload else build_upload(destination))
    except (OSError, ValueError) as exc:
        parser.exit(1, f"Could not stage the line test upload: {exc}\n")
    print(f"Line test upload staged in {output.resolve()}")


if __name__ == "__main__":
    main()
