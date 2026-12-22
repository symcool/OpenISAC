"""Shared simulation-speed criterion for the desktop viewer and acceptance runs."""

from collections import deque
import math

MIN_REALTIME_RATIO = 0.90


def real_time(ratio):
    """Compare unrounded simulated seconds per wall second."""
    return math.isfinite(ratio) and ratio >= MIN_REALTIME_RATIO


def enough_snapshots(updates, simulated_seconds, update_rate):
    """Allow one partial period at the edge of the measurement window."""
    return updates + 1 >= simulated_seconds * update_rate


class ClockWindow:
    """Estimate speed from the last five seconds of truth-stream timestamps."""

    def __init__(self):
        self.samples = deque()

    def append(self, wall, simulated):
        points = self.samples
        if points and (simulated < points[-1][1] or wall - points[-1][0] > 1.5):
            points.clear()
        if not points or wall > points[-1][0]:
            points.append((wall, simulated))
        while len(points) > 1 and wall - points[1][0] >= 5.0:
            points.popleft()
        dt = wall - points[0][0]
        return (simulated - points[0][1]) / dt if dt >= 1.0 else None
