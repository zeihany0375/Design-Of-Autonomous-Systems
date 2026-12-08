"""Clock and scheduling arithmetic shared by the workers and analysis."""
from dataclasses import dataclass
import time

NS = 1_000_000_000
RESET_AT = 5 * NS
PAUSE_NS = NS
JUMP_NS = 20 * NS
GUARD_NS = NS // 4


@dataclass(frozen=True)
class Anchor:
    monotonic: int
    source: int
    uncertainty: int = 0

    @classmethod
    def sample(cls):
        before = time.monotonic_ns()
        source = time.time_ns()
        after = time.monotonic_ns()
        return cls((before + after) // 2, source, after - before)

    def offset(self, elapsed, reset="none"):
        if reset == "pause":
            return elapsed - min(PAUSE_NS, max(0, elapsed - RESET_AT))
        if elapsed >= RESET_AT and reset in ("backward", "forward", "explicit"):
            return elapsed + (JUMP_NS if reset == "forward" else -JUMP_NS)
        return elapsed

    def stamp(self, elapsed, reset="none"):
        return self.source + self.offset(elapsed, reset)


def guarded(offset, now, reset):
    """Drain old DDS events before a clock action and gate new sensor release."""
    if reset == "none":
        return False
    stop = RESET_AT - GUARD_NS
    resume = RESET_AT + GUARD_NS + (PAUSE_NS if reset == "pause" else 0)
    return stop <= offset < resume or (offset < stop <= now)


def due_count(index, rate, current, delivery, last):
    """Number of due events before the end of the acquisition window."""
    available = min(current - delivery, last - 1)
    limit = ((available + 1) * rate + NS - 1) // NS
    return max(0, limit - index)


def age_components(scheduled, source, received, observed_clock):
    mono_age = received - scheduled
    source_age = observed_clock - source
    return mono_age, source_age, source_age - mono_age


def retention(received, denominator):
    return received / denominator if denominator else None


def window_complete(produced, expected, exit_codes):
    return produced == expected and all(code == 0 for code in exit_codes.values())
