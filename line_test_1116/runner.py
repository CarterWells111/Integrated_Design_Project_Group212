"""Run the standalone 16 November route using cooperative navigation."""

from interfaces import ARRIVED, RUNNING
from line_test_1116.route import FINISH, LOADING, RACK


class LineTestMission:
    """Require confirmed arrivals before simulating pickup or unload pauses."""

    WAIT_FOR_START = "WAIT_FOR_START"
    GO_TO_PICKUP = "GO_TO_PICKUP"
    PICK = "PICK"
    GO_TO_DEPOT = "GO_TO_DEPOT"
    DROP = "DROP"
    RETURN = "RETURN"
    DONE = "DONE"
    STOPPED = "STOPPED"
    FAULT = "FAULT"

    _ARRIVAL = {GO_TO_PICKUP: PICK, GO_TO_DEPOT: DROP, RETURN: DONE}

    def __init__(self, navigation, indicators, clock, start_ready, *,
                 pickup_pause_ms=800, unload_pause_ms=800, leg_timeout_ms=45000,
                 run_timeout_ms=180000):
        for value in (pickup_pause_ms, unload_pause_ms, leg_timeout_ms, run_timeout_ms):
            if type(value) is not int or value <= 0:
                raise ValueError("line test timings must be positive integers")
        self.navigation = navigation
        self.indicators = indicators
        self.clock = clock
        self.start_ready = start_ready
        self.leg_timeout_ms = leg_timeout_ms
        self.run_timeout_ms = run_timeout_ms
        self._pauses = {self.PICK: (pickup_pause_ms, LOADING, self.GO_TO_DEPOT),
                        self.DROP: (unload_pause_ms, FINISH, self.RETURN)}
        self.state = self.WAIT_FOR_START
        self.error = None
        self.cleanup_errors = []
        self._run_since = None
        self._state_since = None

    def is_terminal(self):
        return self.state in (self.DONE, self.STOPPED, self.FAULT)

    def tick(self, start=False, stop=False):
        """Process one update. A stop request takes priority over all transitions."""
        if self.is_terminal():
            return self.state
        if stop:
            self.stop()
            return self.state
        try:
            now = self.clock.now_ms()
            self.indicators.update()
            if self.state == self.WAIT_FOR_START:
                if start:
                    if self.start_ready() is not True:
                        self._finish(self.FAULT, "start pose is unconfirmed")
                    else:
                        self._run_since = now
                        self._begin_leg(RACK, self.GO_TO_PICKUP, now)
            elif self.clock.diff_ms(now, self._run_since) >= self.run_timeout_ms:
                self._finish(self.FAULT, "line test run timeout")
            elif self.state in self._ARRIVAL:
                self._navigate(now)
            else:
                duration, target, next_state = self._pauses[self.state]
                if self.clock.diff_ms(now, self._state_since) >= duration:
                    self._begin_leg(target, next_state, now)
        except Exception as exc:
            self._finish(self.FAULT, "adapter failure: " + str(exc))
        return self.state

    def stop(self):
        if not self.is_terminal():
            self._finish(self.STOPPED)

    def _set_state(self, state, now):
        self.state = state
        self._state_since = now
        self.indicators.set_state(state, None)

    def _begin_leg(self, target, state, now):
        self.navigation.start(target)
        self._set_state(state, now)

    def _navigate(self, now):
        if self.clock.diff_ms(now, self._state_since) >= self.leg_timeout_ms:
            self._finish(self.FAULT, "navigation timeout in " + self.state)
            return
        status = self.navigation.update()
        if status == RUNNING:
            return
        if status != ARRIVED:
            error = getattr(self.navigation, "error", None)
            self._finish(self.FAULT, "navigation reported " + str(status)
                         + (": " + str(error) if error else ""))
            return
        state = self._ARRIVAL[self.state]
        if state == self.DONE:
            self._finish(self.DONE)
        else:
            self._set_state(state, self.clock.now_ms())

    def _finish(self, state, error=None):
        self.state = state
        self.error = error
        for name, adapter in (("navigation", self.navigation), ("indicators", self.indicators)):
            try:
                adapter.stop()
            except Exception as exc:
                self.cleanup_errors.append(name + ": " + str(exc))
        if self.cleanup_errors:
            self.state = self.FAULT
            if self.error is None:
                self.error = "shutdown failed"
