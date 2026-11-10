"""Safe desktop entry point and compatibility import for the shared runner."""


from runtime import run


def main():
    # Never instantiate GPIO/PWM or start a demonstration on import/boot.
    print("Phase 1: hardware execution is disabled; no real adapters are configured.")
    print("Desktop demo: python -m tools.simulate")
    print("Read docs/PHASE1.md before connecting real hardware.")


if __name__ == "__main__":
    main()
