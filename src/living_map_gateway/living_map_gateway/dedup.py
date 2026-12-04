"""Duplicate-packet suppression for beacon frames.

``DedupCache(max_items)`` keeps its original behaviour. Passing ``window_s``
also expires a key after that many seconds, so a beacon that legitimately
restarts its sequence counter is not suppressed forever. ``window_s=None``
disables time expiry.
"""
from collections import OrderedDict
import time


class DedupCache:
    def __init__(self, max_items=4096, window_s=None, clock=time.monotonic):
        self.max_items = max_items
        self.window_s = window_s
        self._clock = clock
        self._seen: OrderedDict = OrderedDict()  # key -> time first accepted

    def _expire(self, now):
        if self.window_s is None:
            return
        while self._seen:
            key, t = next(iter(self._seen.items()))
            if now - t <= self.window_s:
                break
            del self._seen[key]

    def accept(self, key) -> bool:
        """True if ``key`` is new (or expired); False if it is a duplicate."""
        now = self._clock()
        self._expire(now)
        if key in self._seen:
            return False
        self._seen[key] = now
        while len(self._seen) > self.max_items:
            self._seen.popitem(last=False)
        return True

    def __len__(self):
        return len(self._seen)
