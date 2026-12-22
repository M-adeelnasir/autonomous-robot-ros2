import math


class WheelOdometry:
    def __init__(self, wheel_radius_m, wheel_separation_m):
        self.radius_m = wheel_radius_m
        self.separation_m = wheel_separation_m

        self.x_m = 0.0
        self.y_m = 0.0
        self.yaw_rad = 0.0

        self.previous_angles = None

    def update(self, left_angle_rad, right_angle_rad):
        if not all(map(math.isfinite, (left_angle_rad, right_angle_rad))):
            return

        if self.previous_angles is None:
            self.previous_angles = (left_angle_rad, right_angle_rad)
            return

        previous_left, previous_right = self.previous_angles
        self.previous_angles = (left_angle_rad, right_angle_rad)

        left_step_m = self.radius_m * (left_angle_rad - previous_left)
        right_step_m = self.radius_m * (right_angle_rad - previous_right)

        forward_step_m = (left_step_m + right_step_m) / 2.0
        turn_step_rad = (
            right_step_m - left_step_m
        ) / self.separation_m

        middle_heading_rad = self.yaw_rad + turn_step_rad / 2.0

        self.x_m += forward_step_m * math.cos(middle_heading_rad)
        self.y_m += forward_step_m * math.sin(middle_heading_rad)
        self.yaw_rad += turn_step_rad
        
        return forward_step_m, turn_step_rad