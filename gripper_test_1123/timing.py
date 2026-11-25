"""Monotonic timing on MicroPython, with a desktop development fallback."""

import time


class SystemClock:
    def now_ms(self):
        if hasattr(time, "ticks_ms"):
            return time.ticks_ms()
        return int(time.monotonic() * 1000)

    def diff_ms(self, newer, older):
        if hasattr(time, "ticks_diff"):
            return time.ticks_diff(newer, older)
        return newer - older

    def sleep_ms(self, duration):
        if hasattr(time, "sleep_ms"):
            time.sleep_ms(duration)
        else:
            time.sleep(duration / 1000)
