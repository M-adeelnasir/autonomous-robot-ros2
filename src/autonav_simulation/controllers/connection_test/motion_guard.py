# Forward-motion policy independent of ROS and simulator APIs.
# Input velocities have already been validated and limited by the caller.

import math


class ForwardObstacleGuard:
    def __init__(self, stop_distance_m: float = 0.35):
        if not math.isfinite(stop_distance_m) or stop_distance_m <= 0.0:
            raise ValueError("Stop distance must be finite and positive.")

        self.stop_distance_m = stop_distance_m
        self.latched = False

    def apply(
        self,
        v: float,
        w: float,
        distance_m: float,
    ) -> tuple[float, float, str]:
        # Once an obstacle triggers the stop, block all motion until restart.
        if self.latched:
            return 0.0, 0.0, "obstacle stop latched"

        if v > 0.0:
            # For this test, require a usable distance before allowing forward motion.
            if not math.isfinite(distance_m) or distance_m < 0.0:
                return 0.0, 0.0, "waiting for usable sonar"

            if distance_m <= self.stop_distance_m:
                self.latched = True
                return 0.0, 0.0, "obstacle stop latched"

        return v, w, "command allowed"
