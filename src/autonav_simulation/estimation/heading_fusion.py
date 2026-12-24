# Combine the turn measured by the gyro with the turn measured by the wheels.
# Independent of ROS. Turns are radians, positive to the left.

# How much of each turn comes from the gyro; the wheels supply the rest.
GYRO_WEIGHT = 0.9

# A larger disagreement than this [rad/s] means the wheels are slipping.
SLIP_LIMIT_RAD_S = 0.1


class HeadingFusion:
    def __init__(self, start_heading_rad: float) -> None:
        self.heading_rad = start_heading_rad
        self.is_slipping = False

    def update(
        self,
        gyro_turn_rad: float,
        wheel_turn_rad: float,
        elapsed_s: float,
    ) -> float:
        # Compare turning speeds, so the limit does not depend on the time step.
        disagreement_rad_s = abs(gyro_turn_rad - wheel_turn_rad) / elapsed_s
        self.is_slipping = disagreement_rad_s > SLIP_LIMIT_RAD_S

        # A slipping wheel says nothing useful about the turn, so ignore it.
        gyro_weight = 1.0 if self.is_slipping else GYRO_WEIGHT

        fused_turn_rad = (
            gyro_weight * gyro_turn_rad
            + (1.0 - gyro_weight) * wheel_turn_rad
        )
        self.heading_rad += fused_turn_rad
        return fused_turn_rad
