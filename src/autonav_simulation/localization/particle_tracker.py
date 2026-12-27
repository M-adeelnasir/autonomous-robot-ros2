# Follows the robot on the saved map with the particle filter, independent of ROS.
# A pose is (x [m], y [m], heading [rad]).

import math

import numpy as np

from particle_filter import (
    FEW,
    MANY,
    ParticleFilter,
    spread_around,
    spread_everywhere,
)
from pose_tracker import MAX_MISS_M, add_poses, reverse_pose, wrap_angle
from saved_map import SavedMap
from scan_matcher import Pose


class ParticleTracker:
    # Has the same parts as PoseTracker, so the localizer can use it instead.
    def __init__(
        self, saved_map: SavedMap, start: Pose, lost: bool, seed: int | None = None
    ) -> None:
        rng = np.random.default_rng(seed)
        if lost:
            particles = spread_everywhere(saved_map, MANY, rng)
        else:
            particles = spread_around(start, FEW, rng)
        self.filter = ParticleFilter(saved_map, particles, rng)
        self.correction = start
        self.last_odometry = None

    def update(
        self, points: list[tuple[float, float]], odometry: Pose
    ) -> tuple[Pose, float, bool]:
        # 1. How far did the robot drive and turn since the last scan?
        if self.last_odometry is not None:
            x_before, y_before, heading_before = self.last_odometry
            turn = wrap_angle(odometry[2] - heading_before)
            middle = heading_before + turn / 2.0
            distance = (odometry[0] - x_before) * math.cos(middle) + (
                odometry[1] - y_before
            ) * math.sin(middle)
            self.filter.move(distance, turn)
        self.last_odometry = odometry

        # 2. Let the scan decide which guesses survive.
        self.filter.see(points)

        # 3. Remember where odometry lies on the map, as PoseTracker does.
        pose = self.filter.pose
        self.correction = add_poses(pose, reverse_pose(odometry))
        miss_m = self.filter.best_miss_m
        return pose, miss_m, miss_m <= MAX_MISS_M
