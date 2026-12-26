# Finds the pose where a LiDAR scan fits the saved map best, independent of ROS.
# A pose is (x [m], y [m], heading [rad]) of the LiDAR in the map's frame.

import math

from saved_map import SavedMap

Pose = tuple[float, float, float]

# The first search looks this far around the guess, in steps of this size.
SEARCH_M = 0.4
STEP_M = 0.1
SEARCH_RAD = math.radians(20.0)
STEP_RAD = math.radians(5.0)

# Then the steps are halved this many times to make the answer more exact.
REFINEMENTS = 5


def scan_to_points(
    ranges: list[float],
    angle_min_rad: float,
    angle_increment_rad: float,
    range_min_m: float,
    range_max_m: float,
) -> list[tuple[float, float]]:
    # Turn each beam (angle + distance) into the point where it ended, as seen from
    # the LiDAR. Every third beam is enough and saves time.
    points = []
    for index in range(0, len(ranges), 3):
        distance_m = ranges[index]
        if range_min_m <= distance_m <= range_max_m:
            angle = angle_min_rad + index * angle_increment_rad
            points.append((distance_m * math.cos(angle), distance_m * math.sin(angle)))
    return points


def average_miss(
    saved_map: SavedMap, points: list[tuple[float, float]], pose: Pose
) -> float:
    # If the robot stood at this pose, how far from a wall would its beams end [m]?
    x_m, y_m, heading = pose
    cos_heading = math.cos(heading)
    sin_heading = math.sin(heading)

    total_m = 0.0
    for forward_m, left_m in points:
        # Turn the point by the robot's heading, then move it to the robot's position.
        total_m += saved_map.distance_to_wall(
            x_m + forward_m * cos_heading - left_m * sin_heading,
            y_m + forward_m * sin_heading + left_m * cos_heading,
        )
    return total_m / len(points)


def find_pose(
    saved_map: SavedMap, points: list[tuple[float, float]], guess: Pose
) -> tuple[Pose, float]:
    if not points:
        raise ValueError("The scan has no usable beams.")

    # 1. Try a coarse grid of poses around the guess and keep the best one.
    moves = round(SEARCH_M / STEP_M)
    turns = round(SEARCH_RAD / STEP_RAD)
    best_pose = guess
    best_miss_m = average_miss(saved_map, points, guess)

    for i in range(-moves, moves + 1):
        for j in range(-moves, moves + 1):
            for k in range(-turns, turns + 1):
                pose = (
                    guess[0] + i * STEP_M,
                    guess[1] + j * STEP_M,
                    guess[2] + k * STEP_RAD,
                )
                miss_m = average_miss(saved_map, points, pose)
                if miss_m < best_miss_m:
                    best_pose, best_miss_m = pose, miss_m

    # 2. Take smaller and smaller steps from the best pose while that helps.
    step_m = STEP_M
    step_rad = STEP_RAD
    for _ in range(REFINEMENTS):
        step_m /= 2.0
        step_rad /= 2.0
        improved = True
        while improved:
            improved = False
            x_m, y_m, heading = best_pose
            for i in (-1, 0, 1):
                for j in (-1, 0, 1):
                    for k in (-1, 0, 1):
                        pose = (
                            x_m + i * step_m,
                            y_m + j * step_m,
                            heading + k * step_rad,
                        )
                        miss_m = average_miss(saved_map, points, pose)
                        if miss_m < best_miss_m:
                            best_pose, best_miss_m = pose, miss_m
                            improved = True

    return best_pose, best_miss_m
