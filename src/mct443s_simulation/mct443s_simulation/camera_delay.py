"""Bounded capture-time camera delivery in simulated time."""
from collections import defaultdict


class CameraDelay:
    """Pair image/calibration by acquisition stamp. Release complete pairs in order."""

    def __init__(self, delay_s, capacity=64):
        self.delay_ns = round(delay_s * 1_000_000_000)
        self.capacity = capacity
        self.reset()

    def reset(self):
        self.pending = defaultdict(dict)
        self.last_released = -1

    def receive(self, stamp_ns, role, message):
        if stamp_ns <= self.last_released:
            return
        self.pending[stamp_ns][role] = message
        while len(self.pending) > self.capacity:
            del self.pending[min(self.pending)]

    def release(self, now_ns):
        pairs = []
        for stamp in sorted(self.pending):
            if stamp + self.delay_ns > now_ns:
                break
            pair = self.pending[stamp]
            if "image" not in pair or "info" not in pair:
                continue
            pairs.append((pair["image"], pair["info"]))
            self.last_released = stamp
        for stamp in tuple(self.pending):
            if stamp <= self.last_released:
                del self.pending[stamp]
        return pairs
