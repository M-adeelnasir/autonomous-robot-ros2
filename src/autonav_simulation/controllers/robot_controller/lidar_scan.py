# Convert one Webots LiDAR sweep to ROS LaserScan order, independent of both APIs.
# Angles are radians in the lidar frame: 0 is forward (+X), positive is left.

import math
from dataclasses import dataclass


@dataclass
class LidarScan:
    # One full turn of distances [m], ordered from angle_min to angle_max.
    ranges: list[float]
    angle_min_rad: float
    angle_max_rad: float
    angle_increment_rad: float
    range_min_m: float
    range_max_m: float


def to_ros_scan(
    webots_ranges: list[float],
    field_of_view_rad: float,
) -> tuple[list[float], float, float, float]:
    count = len(webots_ranges)
    if count == 0 or not math.isfinite(field_of_view_rad) or field_of_view_rad <= 0.0:
        raise ValueError("A scan needs samples and a positive field of view.")

    increment = field_of_view_rad / count

    # Each beam sits in the middle of its slice, so a full circle has no duplicate.
    angle_min = -field_of_view_rad / 2.0 + increment / 2.0
    angle_max = field_of_view_rad / 2.0 - increment / 2.0

    # Webots stores left to right; ROS angles increase from right to left.
    ranges = list(reversed(webots_ranges))

    return ranges, angle_min, angle_max, increment


def nearest_ahead_m(scan: LidarScan, half_width_m: float) -> float:
    # Distance from the LiDAR to the nearest thing in the strip straight ahead.
    # Infinity means that no beam hit anything there.
    nearest = float("inf")
    for index, distance in enumerate(scan.ranges):
        if not math.isfinite(distance) or distance < scan.range_min_m:
            continue

        angle = scan.angle_min_rad + index * scan.angle_increment_rad
        forward = distance * math.cos(angle)
        side = distance * math.sin(angle)
        if forward > 0.0 and abs(side) <= half_width_m:
            nearest = min(nearest, forward)
    return nearest
