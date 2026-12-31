# SLAM: draws the map and finds the robot on it at the same time, independent of ROS.
# 1. Drive:  wheels and gyro say how the robot moved.
# 2. Keep:   every 30 cm or 15 degrees, remember the pose and the scan (a key pose).
# 3. Look:   does this scan fit an older one? Then the robot was here before (a loop).
# 4. Spread: share the mistake of the loop over all poses.
# 5. Draw:   draw every kept scan again from its corrected pose.

import math
from dataclasses import dataclass

import numpy as np

from loop_finder import Loop, LoopFinder
from occupancy_grid import OccupancyGridMap
from pose_graph import Link, optimize, step_between, take_step

Pose = tuple[float, float, float]

# Keep a new pose after driving or turning this much.
KEY_DISTANCE_M = 0.30
KEY_TURN_RAD = math.radians(15.0)

# Typical errors of one drive link. They grow with the distance and the turn.
DRIVE_ERROR = 0.01  # [m] and [rad], also when the robot hardly moved
DRIVE_ERROR_PER_M = 0.05  # [m] and [rad] for each metre
DRIVE_ERROR_PER_RAD = 0.05  # [rad] for each radian turned

# Typical errors of one loop link: 3 cm and about 0.6 degrees.
LOOP_ERROR_M = 0.03
LOOP_ERROR_RAD = 0.01


@dataclass
class Scan:
    # One LiDAR scan as it was measured. Drawing the map needs all of it.
    ranges: list[float]
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float

    def points(self) -> np.ndarray:
        # Where the beams ended, seen from the LiDAR.
        ranges = np.array(self.ranges, dtype=float)
        angles = self.angle_min + self.angle_increment * np.arange(len(ranges))
        good = (ranges >= self.range_min) & (ranges <= self.range_max)
        ranges, angles = ranges[good], angles[good]
        return np.column_stack([ranges * np.cos(angles), ranges * np.sin(angles)])


def drive_trust(step: np.ndarray) -> np.ndarray:
    distance = math.hypot(step[0], step[1])
    position = DRIVE_ERROR + DRIVE_ERROR_PER_M * distance
    heading = position + DRIVE_ERROR_PER_RAD * abs(step[2])
    return 1.0 / np.array([position, position, heading]) ** 2


LOOP_TRUST = 1.0 / np.array([LOOP_ERROR_M, LOOP_ERROR_M, LOOP_ERROR_RAD]) ** 2


class Slam:
    def __init__(self, start: Pose | None = None) -> None:
        # The first pose on the map. Without one, the map starts where odometry does.
        self.start = None if start is None else np.array(start, dtype=float)
        self.finder = LoopFinder()

        # One entry for each key pose.
        self.poses = np.empty((0, 3))  # corrected, on the map
        self.odometry: list[np.ndarray] = []  # as the wheels and gyro said
        self.scans: list[Scan] = []
        self.points: list[np.ndarray] = []
        self.driven_m: list[float] = []

        self.links: list[Link] = []
        self.loops: list[Loop] = []

    def add_scan(self, odometry: Pose, scan: Scan) -> list[Loop] | None:
        # Returns None when the scan was not kept, otherwise the new loops (often none).
        odometry = np.array(odometry, dtype=float)
        if not self.scans:
            if self.start is None:
                self.start = odometry
            self.keep(self.start, odometry, scan, 0.0)
            return []

        # 1. Drive. 2. Keep only poses that are new enough.
        step = step_between(self.odometry[-1], odometry)
        distance = math.hypot(step[0], step[1])
        if distance < KEY_DISTANCE_M and abs(step[2]) < KEY_TURN_RAD:
            return None
        pose = take_step(self.poses[-1], step)
        self.keep(pose, odometry, scan, self.driven_m[-1] + distance)
        new = len(self.poses) - 1
        self.links.append((new - 1, new, step, drive_trust(step)))

        # 3. Look for places where the robot was before.
        loops = self.finder.find(self.poses, self.points, self.driven_m)
        if loops:
            self.add_loops(loops)
        return loops

    def add_loops(self, loops: list[Loop]) -> None:
        # 4. Spread the mistake.
        self.loops += loops
        self.links += [(l.old, l.new, l.step, LOOP_TRUST) for l in loops]
        self.poses = optimize(self.poses, self.links)

    def keep(
        self, pose: np.ndarray, odometry: np.ndarray, scan: Scan, driven_m: float
    ) -> None:
        self.poses = np.vstack([self.poses, pose])
        self.odometry.append(odometry)
        self.scans.append(scan)
        self.points.append(scan.points())
        self.driven_m.append(driven_m)

    def place(self, odometry: Pose) -> np.ndarray:
        # Where the robot is on the map: the last key pose plus the drive since then.
        step = step_between(self.odometry[-1], np.array(odometry, dtype=float))
        return take_step(self.poses[-1], step)

    def without_loops(self) -> np.ndarray:
        # The key poses as wheels and gyro alone would place them, for comparison.
        poses = [self.start]
        for before, now in zip(self.odometry, self.odometry[1:]):
            poses.append(take_step(poses[-1], step_between(before, now)))
        return np.array(poses)


def draw_scan(grid: OccupancyGridMap, pose: np.ndarray, scan: Scan) -> None:
    grid.add_scan(
        *(float(value) for value in pose),
        scan.ranges,
        scan.angle_min,
        scan.angle_increment,
        scan.range_min,
        scan.range_max,
    )


def draw_map(grid: OccupancyGridMap, poses: np.ndarray, scans: list[Scan]) -> None:
    # 5. Draw. The grid must be empty: a wall drawn from a wrong pose cannot be removed.
    for pose, scan in zip(poses, scans):
        draw_scan(grid, pose, scan)
