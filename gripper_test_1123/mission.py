"""Cooperative mission controller with no hardware imports."""

from config import Limits
from interfaces import ARRIVED, DONE, DROP, EMPTY, ERROR, NORTH, PICK, RUNNING, SOUTH, UNKNOWN


class Mission:
    WAIT_FOR_START = "WAIT_FOR_START"
    GO_TO_PICKUP = "GO_TO_PICKUP"
    INSPECT = "INSPECT"
    PICK = "PICK"
    GO_TO_DEPOT = "GO_TO_DEPOT"
    DROP = "DROP"
    RETURN = "RETURN"
    DONE = "DONE"
    STOPPED = "STOPPED"
    FAULT = "FAULT"

    def __init__(self, navigation, cargo, indicators, clock, plan, limits=None):
        self.navigation = navigation
        self.cargo = cargo
        self.indicators = indicators
        self.clock = clock
        self.plan = plan
        self.limits = limits if limits is not None else Limits()
        self.state = self.WAIT_FOR_START
        self.delivery_count = 0
        self.error = None
        self.cleanup_errors = []
        self.skipped = []
        self.pickup_index = 0
        self.polarity = None
        self._run_since = None
        self._state_since = None
        self._inspect_since = None
        self._inspect_count = 0

    def is_terminal(self):
        return self.state in (self.DONE, self.STOPPED, self.FAULT)

    def tick(self, start=False, stop=False):
        """Advance one step. Stop wins; terminal states never auto-restart."""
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
                    self._run_since = now
                    self._next_target(now)
                return self.state
            if self.clock.diff_ms(now, self._run_since) >= self.limits.run_timeout_ms:
                self._fail("run timeout")
            elif self.state in (self.GO_TO_PICKUP, self.GO_TO_DEPOT, self.RETURN):
                self._navigate(now)
            elif self.state == self.INSPECT:
                self._inspect(now)
            elif self.state in (self.PICK, self.DROP):
                self._handle_cargo(now)
            else:
                self._fail("invalid mission state: " + str(self.state))
        except Exception as exc:
            self._fail("adapter failure: " + str(exc))
        return self.state

    def stop(self):
        if not self.is_terminal():
            self.state = self.STOPPED
            self._shutdown()

    def _set_state(self, state, now):
        self.state = state
        self._state_since = now
        self.indicators.set_state(state, self.polarity)

    def _begin_navigation(self, target, state, now):
        self.navigation.start(target)
        self._set_state(state, now)

    def _next_target(self, now):
        self.polarity = None
        if (self.delivery_count >= self.plan.max_deliveries
                or self.pickup_index >= len(self.plan.pickups)):
            self._begin_navigation(self.plan.home, self.RETURN, now)
        else:
            self._begin_navigation(self.plan.pickups[self.pickup_index],
                                   self.GO_TO_PICKUP, now)

    def _navigate(self, now):
        if self.clock.diff_ms(now, self._state_since) >= self.limits.navigation_timeout_ms:
            self._fail("navigation timeout in " + self.state)
            return
        if self.state == self.GO_TO_DEPOT:
            secured = self.cargo.check_holding()
            if secured is False:
                self._fail("payload lost during transport")
                return
            if secured is None:
                self._fail("payload feedback unavailable during transport")
                return
            if secured is not True:
                raise ValueError("invalid holding feedback")
        status = self.navigation.update()
        if status == RUNNING:
            return
        if status != ARRIVED:
            self._fail("navigation reported " + str(status))
            return
        if self.state == self.GO_TO_PICKUP:
            self.cargo.begin_inspection()
            self._inspect_count = 0
            self._inspect_since = None
            self._set_state(self.INSPECT, now)
        elif self.state == self.GO_TO_DEPOT:
            self.cargo.start(DROP)
            self._set_state(self.DROP, now)
        else:
            self.state = self.DONE
            self._shutdown()

    def _inspect(self, now):
        if (self._inspect_since is not None
                and self.clock.diff_ms(now, self._inspect_since)
                < self.limits.inspect_interval_ms):
            return
        self._inspect_since = now
        self._inspect_count += 1
        polarity = self.cargo.inspect()
        if polarity in (NORTH, SOUTH):
            self.polarity = polarity
            self.cargo.start(PICK)
            self._set_state(self.PICK, now)
        elif polarity == EMPTY:
            self._skip(EMPTY, now)
        elif polarity == UNKNOWN:
            if self._inspect_count >= self.limits.inspect_attempts:
                self._skip(UNKNOWN, now)
        else:
            self._fail("invalid inspection result: " + str(polarity))

    def _skip(self, reason, now):
        self.skipped.append((self.plan.pickups[self.pickup_index], reason))
        self.pickup_index += 1
        self._next_target(now)

    def _handle_cargo(self, now):
        if self.clock.diff_ms(now, self._state_since) >= self.limits.cargo_timeout_ms:
            self._fail("cargo timeout in " + self.state)
            return
        status = self.cargo.update()
        if status == RUNNING:
            return
        if status != DONE:
            detail = getattr(self.cargo, "error", None)
            self._fail("cargo reported " + str(status) + (": " + detail if detail else ""))
            return
        if self.state == self.PICK:
            pickup = self.plan.pickups[self.pickup_index]
            target = self.plan.depot_for(pickup, self.polarity)
            self._begin_navigation(target, self.GO_TO_DEPOT, now)
        else:
            self.delivery_count += 1
            self.pickup_index += 1
            self._next_target(now)

    def _fail(self, reason):
        self.error = reason
        self.state = self.FAULT
        self._shutdown()

    def _shutdown(self):
        # Attempt every stop even when another adapter's stop raises an error.
        for name, adapter in (("navigation", self.navigation),
                              ("cargo", self.cargo),
                              ("indicators", self.indicators)):
            try:
                adapter.stop()
            except Exception as exc:
                self.cleanup_errors.append(name + ": " + str(exc))
        if self.cleanup_errors:
            if self.error is None:
                self.error = "shutdown failed"
            self.state = self.FAULT
