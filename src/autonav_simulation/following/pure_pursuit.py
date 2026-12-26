# Steers a robot along a path by aiming at a point a little ahead, independent of ROS.
# Positions are metres and angles are radians, all in the map's frame.

import math

Point = tuple[float, float]

# Aim this far ahead on the path. Smaller follows more tightly but wobbles more.
LOOK_AHEAD_M = 0.30

SPEED_M_S = 0.15
SLOWEST_M_S = 0.05
MAX_TURN_RAD_S = 0.5

# If the target is further to the side than this, turn on the spot first.
TURN_FIRST_RAD = math.radians(45.0)
TURN_ON_SPOT_RAD_S = 0.4

# Close enough to the goal to stop.
GOAL_REACHED_M = 0.08

# Look for the nearest point only this many points further along the path.
SEARCH_POINTS = 20


class PurePursuit:
    def __init__(self, path: list[Point]) -> None:
        self.path = path

        # Index of the path point nearest to the robot; it only moves forward.
        self.nearest = 0

    def command(self, x_m: float, y_m: float, heading: float) -> tuple[float, float]:
        # Returns forward speed [m/s] and turning speed [rad/s]; (0, 0) at the goal.
        robot = (x_m, y_m)
        goal_distance = math.dist(robot, self.path[-1])
        if goal_distance <= GOAL_REACHED_M:
            return 0.0, 0.0

        target = self._find_target(robot)

        # Where is the target, seen from the robot?
        across = target[0] - x_m
        up = target[1] - y_m
        forward_m = across * math.cos(heading) + up * math.sin(heading)
        left_m = -across * math.sin(heading) + up * math.cos(heading)
        angle = math.atan2(left_m, forward_m)

        if abs(angle) > TURN_FIRST_RAD:
            return 0.0, math.copysign(TURN_ON_SPOT_RAD_S, angle)

        # Slow down near the goal, then drive the circle that passes through the target.
        speed = min(SPEED_M_S, max(SLOWEST_M_S, 0.5 * goal_distance))
        turn = speed * 2.0 * left_m / (forward_m**2 + left_m**2)

        # If the circle is too tight, drive slower on the same circle.
        if abs(turn) > MAX_TURN_RAD_S:
            speed *= MAX_TURN_RAD_S / abs(turn)
            turn = math.copysign(MAX_TURN_RAD_S, turn)
        return speed, turn

    def _find_target(self, robot: Point) -> Point:
        ahead = range(
            self.nearest, min(self.nearest + SEARCH_POINTS, len(self.path))
        )
        self.nearest = min(ahead, key=lambda i: math.dist(robot, self.path[i]))

        # The first point that is far enough ahead, or the goal near the end.
        for point in self.path[self.nearest :]:
            if math.dist(robot, point) >= LOOK_AHEAD_M:
                return point
        return self.path[-1]
