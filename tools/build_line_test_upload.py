"""Stage the board files for the 16 November line test."""

import argparse
import ast
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUTPUT = REPO_ROOT / "local" / "line_test_1116_upload"
MANUAL_OUTPUT = REPO_ROOT / "local" / "line_test_manual_single"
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


def build_manual(output):
    """Bundle the shared controller sources into one MicroPython script."""
    sections = ['"""Generated hand-push check. Rebuild from the repository sources."""']
    for path, names in MANUAL_SOURCES:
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
    sections.append('if __name__ == "__main__":\n'
                    '    run(tuple(int(input(side + " GPIO: "))\n'
                    '              for side in ("Front", "Rear", "Left", "Right")))')
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    with (output / "manual_push.py").open("x", encoding="utf-8") as script:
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
    parser.add_argument("--manual", action="store_true", help="stage the REPL hand-push program")
    parser.add_argument("--output", type=Path, help="new or empty output directory")
    args = parser.parse_args()
    destination = args.output or (MANUAL_OUTPUT if args.manual else DEFAULT_OUTPUT)
    try:
        output = build_manual(destination) if args.manual else build_upload(destination)
    except (OSError, ValueError) as exc:
        parser.exit(1, f"Could not stage the line test upload: {exc}\n")
    print(f"Line test upload staged in {output.resolve()}")


if __name__ == "__main__":
    main()
