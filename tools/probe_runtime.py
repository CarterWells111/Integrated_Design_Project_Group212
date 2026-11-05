"""Run explicitly in the board REPL to inspect firmware; no pins are touched."""

import sys


def report():
    print("Runtime inspection only; no GPIO, PWM, motors or network are configured.")
    print("implementation:", sys.implementation)
    print("version:", sys.version)
    try:
        import os
        print("board:", os.uname())
    except (AttributeError, ImportError):
        print("board: os.uname unavailable; inspect the controller label")
    if getattr(sys.implementation, "name", None) != "micropython":
        print("DESKTOP RESULT: this is not evidence of the robot's firmware.")


if __name__ == "__main__":
    report()
