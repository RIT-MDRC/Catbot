"""Idle-only FIFO for allowlisted offline processes; no shell interpretation."""

import threading
from collections import deque

from catbot_supervisor.jobs import Jobs


class OfflineQueue:
    def __init__(self, commands, *, max_pending=16):
        if max_pending < 1:
            raise ValueError("max_pending must be positive")
        self.jobs = Jobs(commands)
        self.pending = deque()
        self.active = None
        self.max_pending = max_pending
        self.cancelled = 0
        self.last_cancellation_reason = ""
        # The supervisor tick and the job service (on its own executor
        # thread while it waits for a policy stop) both reach the queue.
        self._lock = threading.RLock()

    def enqueue(self, name):
        with self._lock:
            self.jobs.validate_name(name)
            if name == self.active or name in self.pending:
                return
            if len(self.pending) >= self.max_pending:
                raise ValueError("offline queue full")
            self.pending.append(name)

    def cancel(self, name, now):
        with self._lock:
            self.jobs.validate_name(name)
            self.pending = deque(value for value in self.pending if value != name)
            self.jobs.stop(name, now)

    def tick(self, now, *, idle, reason="Robot is not idle"):
        """Cancel on loss of eligibility; a cancelled job is never auto-resumed."""
        with self._lock:
            if not idle:
                cancelled = len(self.pending) + sum(
                    self.jobs.running(name) for name in list(self.jobs.children)
                )
                if cancelled:
                    self.cancelled += cancelled
                    self.last_cancellation_reason = reason
                self.pending.clear()
                for name in list(self.jobs.children):
                    self.jobs.stop(name, now)
            self.jobs.tick(now)
            if self.active not in self.jobs.children:
                self.active = None
            if idle and self.active is None and not self.jobs.children and self.pending:
                name = self.pending.popleft()
                try:
                    self.jobs.start(name, now)
                    self.active = name
                except OSError as error:
                    self.jobs.errors[name] = str(error)

    def status(self):
        with self._lock:
            return {
                "pending": list(self.pending),
                "capacity": self.max_pending,
                "cancelled": self.cancelled,
                "last_cancellation_reason": self.last_cancellation_reason,
                "active": self.active,
                "jobs": self.jobs.status(),
            }

    def close(self):
        with self._lock:
            self.pending.clear()
            self.jobs.close()
