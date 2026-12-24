# Turn sonar responses into metres and smooth them, independent of ROS and Webots.

import math
from collections import deque

# The Webots sonar answers 1024 at 0 m, falling evenly to 0 at 5 m.
MAX_RESPONSE = 1024.0
MAX_RANGE_M = 5.0


def response_to_metres(response: float) -> float:
    if not math.isfinite(response):
        return float("nan")

    # No echo: nothing within range.
    if response <= 0.0:
        return float("inf")

    # Noise can push a very close response above the maximum.
    bounded = min(response, MAX_RESPONSE)
    return MAX_RANGE_M * (1.0 - bounded / MAX_RESPONSE)


# Median filter for one sonar beam; call update() exactly once per reading.
class SonarMedianFilter:
    def __init__(self, window_size: int = 5):
        # An odd size has a true middle value, so no averaging is needed.
        if window_size < 1 or window_size % 2 == 0:
            raise ValueError("Window size must be a positive odd number.")

        self.window_size = window_size
        # deque drops the oldest sample automatically once it is full.
        self.samples = deque(maxlen=window_size)

    def update(self, distance_m: float) -> float:
        # NaN has no order, so it cannot be sorted; discard history and wait.
        if math.isnan(distance_m):
            self.samples.clear()
            return float("nan")

        # +Inf (no echo) is kept: it sorts as "very far", so one miss is ignored.
        self.samples.append(distance_m)

        # NaN makes the guard hold forward motion until the window is full.
        if len(self.samples) < self.window_size:
            return float("nan")

        return sorted(self.samples)[self.window_size // 2]
