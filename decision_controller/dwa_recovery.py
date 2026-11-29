class DwaRecovery:
    """Try one turn after two seconds of continuous false /exist_path reports."""

    STUCK_SECONDS = 2.0

    def __init__(self, turn_duration):
        self.turn_duration = turn_duration
        self.blocked_since = None
        self.last_report = None
        self.turn_end = None

    def observe_path(self, exists, now, timeout):
        if exists:
            self.blocked_since = None
            self.turn_end = None
        elif self.blocked_since is None or now - self.last_report >= timeout:
            self.blocked_since = now
            self.cancel_turn(now)
        self.last_report = now

    def should_turn(self, now, *, allowed, timeout):
        if self.blocked_since is None:
            return False
        if not allowed or now - self.last_report >= timeout:
            self.cancel_turn(now)
            return False
        if self.turn_end is None and now - self.blocked_since >= self.STUCK_SECONDS:
            self.turn_end = now + self.turn_duration
        return self.turn_end is not None and now < self.turn_end

    def cancel_turn(self, now):
        if self.turn_end is not None:
            self.turn_end = min(now, self.turn_end)
