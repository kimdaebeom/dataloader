"""Monotonic playback pacing, independent of ROS and message timestamps.

The caller serializes access to this clock with its control lock.
"""

import math
import time


class PlaybackClock:
    """Map elapsed dataset seconds to a monotonic wall clock, as rosbag does."""

    def __init__(self, rate=1.0, paused=False, now=None):
        self._now = now or time.monotonic
        self._rate = self.validate_rate(rate)
        self._paused = paused
        self._elapsed = 0.0
        self._wall = self._now()

    @staticmethod
    def validate_rate(rate):
        rate = float(rate)
        if not math.isfinite(rate) or rate <= 0:
            raise ValueError("playback rate must be finite and greater than zero")
        return rate

    def _snapshot(self):
        wall = self._now()
        if not self._paused:
            self._elapsed += (wall - self._wall) * self._rate
        self._wall = wall

    def set_paused(self, paused):
        self._snapshot()
        self._paused = paused

    def set_rate(self, rate):
        rate = self.validate_rate(rate)
        self._snapshot()
        self._rate = rate

    def delay_until(self, elapsed, allow_negative=False):
        """Wall seconds to a deadline; optionally retain negative lateness."""
        self._snapshot()
        delay = (elapsed - self._elapsed) / self._rate
        return delay if allow_negative else max(0.0, delay)
