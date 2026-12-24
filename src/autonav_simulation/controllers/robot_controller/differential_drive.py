# Size of the Pioneer's wheels, and the step from robot speed to wheel speeds.
# Independent of ROS and Webots.

WHEEL_RADIUS_M = 0.0975

# Distance between the centres of the two wheels.
WHEEL_SEPARATION_M = 0.33


def to_wheel_speeds(v: float, w: float) -> tuple[float, float]:
    # v is forward speed [m/s], w is turning speed [rad/s], positive to the left.
    # To turn left, the left wheel goes slower and the right wheel faster.
    left_rad_s = (v - w * WHEEL_SEPARATION_M / 2.0) / WHEEL_RADIUS_M
    right_rad_s = (v + w * WHEEL_SEPARATION_M / 2.0) / WHEEL_RADIUS_M
    return left_rad_s, right_rad_s
