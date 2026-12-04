from bisect import bisect_right
from math import isfinite


class DwaRecovery:
    """Alternate turn directions after two seconds of continuous false reports."""

    STUCK_SECONDS = 2.0

    def __init__(self, initial_duration, ratio, max_attempts):
        if not isfinite(initial_duration) or initial_duration <= 0.0:
            raise ValueError('recovery_turn_initial_duration must be positive and finite')
        if not isfinite(ratio) or ratio <= 1.0:
            raise ValueError('recovery_turn_ratio must be finite and greater than one')
        if max_attempts < 1:
            raise ValueError('recovery_turn_max_attempts must be positive')

        self._turn_deadlines = []
        elapsed = 0.0
        duration = initial_duration
        for _ in range(max_attempts):
            elapsed += duration
            if not isfinite(elapsed):
                raise ValueError('the total recovery turn duration must be finite')
            self._turn_deadlines.append(elapsed)
            duration *= ratio

        self.blocked_since = None
        self.last_report = None
        self._eligible_since = None
        self._turn_started_at = None

    def observe_path(self, exists, now, timeout, *, allowed):
        if exists:
            self.blocked_since = None
            self.cancel_turn()
        else:
            if self.blocked_since is None or now - self.last_report >= timeout:
                self.blocked_since = now
                self.cancel_turn()
            if not allowed:
                self.cancel_turn()
            elif self._eligible_since is None:
                self._eligible_since = now
        self.last_report = now

    def turn_direction(self, now, *, allowed, timeout) -> int:
        """Return the configured direction multiplier, or zero when stopped."""
        if self.blocked_since is None:
            return 0
        if not allowed or now - self.last_report >= timeout:
            self.cancel_turn()
            return 0
        if self._eligible_since is None:
            return 0
        if self._turn_started_at is None:
            if now - self._eligible_since < self.STUCK_SECONDS:
                return 0
            self._turn_started_at = now

        elapsed = now - self._turn_started_at
        attempt = bisect_right(self._turn_deadlines, elapsed)
        if attempt == len(self._turn_deadlines):
            return 0
        return 1 if attempt % 2 == 0 else -1

    def cancel_turn(self):
        self._eligible_since = None
        self._turn_started_at = None
