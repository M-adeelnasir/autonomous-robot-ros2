# Keeps the robot's place on the map correct while it drives, independent of ROS.
# A pose is (x [m], y [m], heading [rad]).

import math

from saved_map import SavedMap
from scan_matcher import Pose, find_pose

# Each scan moves the answer only this part of the way, so one odd scan cannot
# make the robot jump.
TRUST = 0.2

# A worse fit than this means the scan does not match the map, so it is ignored.
MAX_MISS_M = 0.10


def wrap_angle(angle_rad: float) -> float:
    # Bring an angle into the range -pi to pi.
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def add_poses(first: Pose, second: Pose) -> Pose:
    # Start at the first pose, then make the second move from there.
    x_m, y_m, heading = first
    forward_m, left_m, turn = second
    return (
        x_m + forward_m * math.cos(heading) - left_m * math.sin(heading),
        y_m + forward_m * math.sin(heading) + left_m * math.cos(heading),
        wrap_angle(heading + turn),
    )


def reverse_pose(pose: Pose) -> Pose:
    # The move that leads from this pose back to the start.
    x_m, y_m, heading = pose
    return (
        -x_m * math.cos(heading) - y_m * math.sin(heading),
        x_m * math.sin(heading) - y_m * math.cos(heading),
        -heading,
    )


class PoseTracker:
    def __init__(self, saved_map: SavedMap, start_correction: Pose) -> None:
        self.saved_map = saved_map

        # Map pose = correction + odometry pose.
        self.correction = start_correction

    def update(
        self, points: list[tuple[float, float]], odometry: Pose
    ) -> tuple[Pose, float, bool]:
        # 1. Guess: the newest odometry with the correction we already know.
        guess = add_poses(self.correction, odometry)
        if not points:
            return guess, math.inf, False

        # 2. Let the LiDAR and the map look for a better pose near the guess.
        found, miss_m = find_pose(self.saved_map, points, guess)
        if miss_m > MAX_MISS_M:
            return guess, miss_m, False

        # 3. Move part of the way from the guess to the pose that was found.
        pose = (
            guess[0] + TRUST * (found[0] - guess[0]),
            guess[1] + TRUST * (found[1] - guess[1]),
            wrap_angle(guess[2] + TRUST * wrap_angle(found[2] - guess[2])),
        )

        # 4. Remember the new correction for the next scan.
        self.correction = add_poses(pose, reverse_pose(odometry))
        return pose, miss_m, True
