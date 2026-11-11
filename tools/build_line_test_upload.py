"""Stage the board files for the 16 November line test."""

import argparse
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUTPUT = REPO_ROOT / "local" / "line_test_1116_upload"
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


def build_upload(output=DEFAULT_OUTPUT):
    """Copy the approved files into a new or empty directory."""
    output = Path(output)
    contents = [(destination, (REPO_ROOT / source).read_bytes())
                for source, destination in UPLOAD_FILES]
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
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT,
                        help="new or empty output directory (default: %(default)s)")
    args = parser.parse_args()
    try:
        output = build_upload(args.output)
    except (OSError, ValueError) as exc:
        parser.exit(1, f"Could not stage the line test upload: {exc}\n")
    print(f"Line test upload staged in {output.resolve()}")


if __name__ == "__main__":
    main()
