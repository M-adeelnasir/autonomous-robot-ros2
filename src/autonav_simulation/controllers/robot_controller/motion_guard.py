# Forward-motion policy independent of ROS and simulator APIs.
# Input velocities have already been validated and limited by the caller.

import math


class ForwardObstacleGuard:
    def __init__(self, stop_distance_m: float = 0.35):
        if not math.isfinite(stop_distance_m) or stop_distance_m <= 0.0:
            raise ValueError("Stop distance must be finite and positive.")

        self.stop_distance_m = stop_distance_m

    def apply(
        self,
        v: float,
        w: float,
        distance_m: float,
    ) -> tuple[float, float, str]:
        # Only forward motion is dangerous here; the sensors cannot see behind.
        if v > 0.0:
            if not math.isfinite(distance_m) or distance_m < 0.0:
                return 0.0, 0.0, "waiting for a usable distance"

            # Keep the turn, so the robot can turn away and drive around the obstacle.
            if distance_m <= self.stop_distance_m:
                return 0.0, w, "obstacle ahead, forward motion blocked"

        return v, w, "command allowed"
