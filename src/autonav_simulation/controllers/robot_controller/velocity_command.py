# Keeps the newest speed request, within safe limits, independent of ROS and Webots.
# v is forward speed [m/s] and w is turning speed [rad/s], positive to the left.

import math
import time

MAX_SPEED_M_S = 0.15
MAX_TURN_RAD_S = 0.5

# Stop if no new request arrives in time. This is real time, not simulation time.
TIMEOUT_S = 0.5


def limit(value: float, maximum: float) -> float:
    return max(-maximum, min(maximum, value))


class VelocityCommand:
    def __init__(self) -> None:
        self.v = 0.0
        self.w = 0.0

        # None means there is no valid request.
        self.received_at_s = None

    def receive(self, v: float, w: float) -> None:
        # NaN or infinity must never reach the motors.
        if not math.isfinite(v) or not math.isfinite(w):
            self.received_at_s = None
            return

        self.v = limit(v, MAX_SPEED_M_S)
        self.w = limit(w, MAX_TURN_RAD_S)
        self.received_at_s = time.monotonic()

    def current(self) -> tuple[float, float]:
        if (
            self.received_at_s is None
            or time.monotonic() - self.received_at_s >= TIMEOUT_S
        ):
            return 0.0, 0.0
        return self.v, self.w
