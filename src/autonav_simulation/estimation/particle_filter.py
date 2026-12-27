# Particle filter: many guesses of the robot's pose, and the best ones survive.
# Independent of ROS. particles is a table with one row per guess:
# x [m], y [m], heading [rad] on the map.

import math

import numpy as np

from saved_map import MAX_DISTANCE_M, SavedMap
from scan_matcher import Pose

# Size of the random mistakes, as variances like Q in the EKF: more driving, more doubt.
Q_DISTANCE = 3e-2  # [m^2] for each metre: about 17 cm after 1 m, in case the wheels slip
Q_HEADING = 1e-4  # [rad^2] for each metre: about 0.6 degrees after 1 m
Q_TURN = 1e-3  # [rad^2] for each radian turned: about 1.8 degrees
Q_SLIDE = 2e-4  # [m^2] for each radian turned: wheels slide about 1.4 cm

# The average miss that is still normal for a good guess [m]. A lost robot judges more
# gently, so that one lucky scan cannot throw the true place away too early.
S_M = 0.05
S_LOST_M = 0.25

# Compare with the LiDAR only after moving this much. A robot that stands still sees the
# same scan again and again, and counting it many times would make the filter too sure.
MIN_DRIVE_M = 0.05
MIN_TURN_RAD = math.radians(3.0)

# A known start needs few guesses; a lost robot needs them all over the map. In tests
# from five places, 10000 always found the robot and 3000 sometimes chose a wrong place.
FEW = 500
MANY = 10000

# While the robot is lost, new copies are spread this much: x [m], y [m], heading [rad].
# Identical copies would all keep the same mistake, so none could move closer to the truth.
COPY_SPREAD = (0.05, 0.05, math.radians(3.0))

# The robot is found when the guesses lie this close together (typical distance) [m].
FOUND_M = 0.25

# The robot cannot stand closer to a wall than this [m].
ROBOT_RADIUS_M = 0.25


def spread_around(start: Pose, count: int, rng: np.random.Generator) -> np.ndarray:
    # Known start: within about 5 cm and 3 degrees.
    return rng.normal(start, (0.05, 0.05, math.radians(3.0)), (count, 3))


def spread_everywhere(
    saved_map: SavedMap, count: int, rng: np.random.Generator
) -> np.ndarray:
    # Lost robot: anywhere on the free floor, facing any way.
    floor = np.array(saved_map.ros_data) == 0
    roomy = np.array(saved_map.distances) >= ROBOT_RADIUS_M
    rows, columns = np.divmod(np.flatnonzero(floor & roomy), saved_map.width_cells)
    cell = rng.integers(len(rows), size=count)

    # A random place inside the chosen cell, so guesses do not sit on a grid.
    x = saved_map.origin_x_m + (columns[cell] + rng.random(count)) * saved_map.resolution_m
    y = saved_map.origin_y_m + (rows[cell] + rng.random(count)) * saved_map.resolution_m
    return np.column_stack([x, y, rng.uniform(-math.pi, math.pi, count)])


def move(
    particles: np.ndarray, distance: float, turn: float, rng: np.random.Generator
) -> np.ndarray:
    # Every guess drives too, each with its own small random mistake.
    count = len(particles)
    distance_noise = math.sqrt(Q_DISTANCE * abs(distance))
    turn_noise = math.sqrt(Q_HEADING * abs(distance) + Q_TURN * abs(turn))
    d = distance + rng.normal(0.0, distance_noise, count)
    t = turn + rng.normal(0.0, turn_noise, count)
    slide = rng.normal(0.0, math.sqrt(Q_SLIDE * abs(turn)), (count, 2))

    middle = particles[:, 2] + t / 2.0
    return np.column_stack(
        [
            particles[:, 0] + d * np.cos(middle) + slide[:, 0],
            particles[:, 1] + d * np.sin(middle) + slide[:, 1],
            particles[:, 2] + t,
        ]
    )


def weigh(misses: np.ndarray, s: float) -> np.ndarray:
    # Small miss: weight near 1. Large miss: weight near 0. Together they make 1.
    marks = np.exp(-(misses**2) / (2.0 * s**2))
    return marks / marks.sum()


def useful(weights: np.ndarray) -> float:
    # How many guesses still matter: all of them when equal, 1 when one has everything.
    return 1.0 / np.sum(weights**2)


def resample(
    particles: np.ndarray, weights: np.ndarray, count: int, rng: np.random.Generator
) -> np.ndarray:
    # copies = weight x number of guesses. Evenly spaced arrows over a bar whose
    # pieces are the weights do the rounding, so the total is always right.
    arrows = (rng.random() + np.arange(count)) / count
    chosen = np.searchsorted(np.cumsum(weights), arrows)
    return particles[np.minimum(chosen, len(particles) - 1)]


def estimate(particles: np.ndarray, weights: np.ndarray) -> Pose:
    # The average, where guesses with more weight count more. Headings go round,
    # so their directions are averaged instead of their numbers.
    x, y = weights @ particles[:, :2]
    heading = math.atan2(
        weights @ np.sin(particles[:, 2]), weights @ np.cos(particles[:, 2])
    )
    return float(x), float(y), heading


class ParticleFilter:
    # Puts the steps together: call move() for every drive and see() for every scan.
    def __init__(
        self, saved_map: SavedMap, particles: np.ndarray, rng: np.random.Generator
    ) -> None:
        self.saved_map = saved_map
        self.distances = np.array(saved_map.distances)
        self.particles = particles
        self.weights = np.full(len(particles), 1.0 / len(particles))
        self.rng = rng

        # Compare the very first scan as well.
        self.driven_m = MIN_DRIVE_M
        self.turned_rad = 0.0
        self.best_miss_m = MAX_DISTANCE_M

    @property
    def pose(self) -> Pose:
        return estimate(self.particles, self.weights)

    @property
    def spread_m(self) -> float:
        # Typical distance between a guess and the average place.
        x, y, _ = self.pose
        away = (self.particles[:, 0] - x) ** 2 + (self.particles[:, 1] - y) ** 2
        return math.sqrt(self.weights @ away)

    @property
    def is_found(self) -> bool:
        return self.spread_m < FOUND_M

    def move(self, distance: float, turn: float) -> None:
        self.particles = move(self.particles, distance, turn, self.rng)
        self.driven_m += abs(distance)
        self.turned_rad += abs(turn)

    def see(self, points: list[tuple[float, float]]) -> bool:
        moved = self.driven_m >= MIN_DRIVE_M or self.turned_rad >= MIN_TURN_RAD
        if not points or not moved:
            return False
        self.driven_m = 0.0
        self.turned_rad = 0.0

        misses = self.misses(points)
        self.best_miss_m = float(misses.min())
        weights = self.weights * weigh(misses, S_M if self.is_found else S_LOST_M)
        self.weights = weights / weights.sum()

        # Resampling always loses some guesses, so wait until half of them are useless.
        if useful(self.weights) < len(self.particles) / 2:
            is_found = self.is_found
            count = FEW if is_found else len(self.particles)
            self.particles = resample(self.particles, self.weights, count, self.rng)
            if not is_found:
                self.particles += self.rng.normal(0.0, COPY_SPREAD, (count, 3))
            self.weights = np.full(count, 1.0 / count)
        return True

    def misses(self, points: list[tuple[float, float]]) -> np.ndarray:
        # average_miss() from scan_matcher.py, for all guesses at the same time.
        forward, left = np.array(points).T
        x, y, heading = self.particles.T[:, :, None]
        cos, sin = np.cos(heading), np.sin(heading)
        saved = self.saved_map
        columns = np.floor(
            (x + forward * cos - left * sin - saved.origin_x_m) / saved.resolution_m
        ).astype(int)
        rows = np.floor(
            (y + forward * sin + left * cos - saved.origin_y_m) / saved.resolution_m
        ).astype(int)

        inside = (
            (columns >= 0)
            & (columns < saved.width_cells)
            & (rows >= 0)
            & (rows < saved.height_cells)
        )
        cells = np.where(inside, rows * saved.width_cells + columns, 0)
        return np.where(inside, self.distances[cells], MAX_DISTANCE_M).mean(axis=1)
