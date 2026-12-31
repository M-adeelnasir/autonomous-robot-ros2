# Answers "have I been here before?" by laying a new LiDAR scan on older ones.
# Independent of ROS. A wrong loop destroys the map, so a loop must pass three checks:
#   1. possible: the old place is no further away than the drift can explain
#   2. good fit: most dots meet, with a small miss
#   3. friends:  a loop from another key pose close by says the same

import math
from dataclasses import dataclass

import numpy as np

from pose_graph import step_between, take_step, wrap

# The last few key poses are always near, so they are not a loop.
SKIP_LAST = 8

# Test at most this many old places for each new key pose, the nearest ones first.
MOST_TESTS = 10

# Two scans show enough of the same walls when they were taken this close together.
NEAR_M = 1.0

# Check 1. The possible drift grows with the distance driven since the old pose.
DRIFT_START_M = 0.30
DRIFT_PER_M = 0.10
MOST_DRIFT_M = 1.50
DRIFT_START_RAD = math.radians(10.0)
DRIFT_RAD_PER_M = math.radians(2.0)
MOST_DRIFT_RAD = math.radians(35.0)

# Check 2. A dot meets the old scan when an old dot is this close.
MEET_M = 0.12
LEAST_SHARE = 0.75
MOST_MISS_M = 0.04

# Check 3. The friend must be this near in time, and agree this well.
FRIEND_WITHIN = 3
AGREE_M = 0.10
AGREE_RAD = math.radians(3.0)

# Matching: dots further apart than this do not pull. The limit gets smaller.
PULL_LIMITS_M = [0.5, 0.25, MEET_M]
MOST_ROUNDS = 12  # for each limit
SMALL_STEP = 1e-3  # stop earlier when the scan moves less than this [m or rad]
LEAST_DOTS = 30


@dataclass(eq=False)
class Loop:
    old: int
    new: int
    step: np.ndarray  # the new pose as seen from the old one
    is_sure: bool = False  # True once a friend agrees


def move_points(points: np.ndarray, step: np.ndarray) -> np.ndarray:
    c, s = math.cos(step[2]), math.sin(step[2])
    return points @ np.array([[c, s], [-s, c]]) + step[:2]


def nearest(old: np.ndarray, new: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    # For each new dot: which old dot is the nearest, and how far away is it?
    squared = ((new[:, None] - old[None]) ** 2).sum(axis=2)
    which = squared.argmin(axis=1)
    return which, np.sqrt(squared[np.arange(len(new)), which])


def match_scans(
    old: np.ndarray, new: np.ndarray, guess: np.ndarray
) -> tuple[np.ndarray, float, float]:
    # Move the new scan until it lies on the old one (ICP: iterative closest point).
    # Returns the step, the share of dots that meet, and their average miss [m].
    # Every third new dot is enough. The old scan stays complete: with gaps between its
    # dots, a perfect match would still have a large miss on walls far away.
    step = np.array(guess, dtype=float)
    new = new[::3]
    if len(old) < LEAST_DOTS or len(new) < LEAST_DOTS:
        return step, 0.0, math.inf

    for limit_m in PULL_LIMITS_M:
        for _ in range(MOST_ROUNDS):
            # 1. Pair each new dot with the nearest old dot.
            which, distance = nearest(old, move_points(new, step))
            near = distance < limit_m
            if near.sum() < LEAST_DOTS:
                return step, 0.0, math.inf
            a, b = old[which[near]], new[near]

            # 2. Find the turn and the move that bring these pairs together best.
            before = step
            a_middle, b_middle = a.mean(axis=0), b.mean(axis=0)
            H = (b - b_middle).T @ (a - a_middle)
            turn = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
            step = np.array([0.0, 0.0, turn])
            step[:2] = a_middle - move_points(b_middle, step)
            if np.abs(step - before).max() < SMALL_STEP:
                break

    _, distance = nearest(old, move_points(new, step))
    meets = distance < MEET_M
    if not meets.any():
        return step, 0.0, math.inf
    return step, float(meets.mean()), float(distance[meets].mean())


def possible_drift_m(driven_m: float) -> float:
    return min(MOST_DRIFT_M, DRIFT_START_M + DRIFT_PER_M * driven_m)


def is_possible(guess: np.ndarray, step: np.ndarray, driven_m: float) -> bool:
    # Would this loop move the new pose further than the drift can explain?
    most_rad = min(MOST_DRIFT_RAD, DRIFT_START_RAD + DRIFT_RAD_PER_M * driven_m)
    return (
        math.dist(guess[:2], step[:2]) <= possible_drift_m(driven_m)
        and abs(wrap(guess[2] - step[2])) <= most_rad
    )


def agree(first: Loop, second: Loop, poses: np.ndarray) -> bool:
    # Each loop says where its new pose really is. Between two near key poses the
    # wheels are still right, so the step between those two places must fit them.
    place_1 = take_step(poses[first.old], first.step)
    place_2 = take_step(poses[second.old], second.step)
    wheels = step_between(poses[first.new], poses[second.new])
    loops = step_between(place_1, place_2)
    return (
        math.dist(wheels[:2], loops[:2]) <= AGREE_M
        and abs(wrap(wheels[2] - loops[2])) <= AGREE_RAD
    )


class LoopFinder:
    def __init__(self) -> None:
        # Loops of the last few key poses that passed checks 1 and 2.
        self.recent: list[Loop] = []

    def find(
        self, poses: np.ndarray, scans: list[np.ndarray], driven_m: list[float]
    ) -> list[Loop]:
        # Look for loops that end at the newest key pose. driven_m is the distance the
        # robot had driven at each key pose. Returns only loops that are sure now.
        new = len(poses) - 1
        self.recent = [loop for loop in self.recent if new - loop.new <= FRIEND_WITHIN]

        fits = []
        for old in self.near_places(poses, driven_m):
            guess = step_between(poses[old], poses[new])
            step, share, miss_m = match_scans(scans[old], scans[new], guess)
            if share < LEAST_SHARE or miss_m > MOST_MISS_M:
                continue
            if is_possible(guess, step, driven_m[new] - driven_m[old]):
                fits.append(Loop(old, new, step))

        # A friend makes both loops sure, so an older one can become sure now too.
        sure = []
        for fit in fits:
            for friend in self.recent:
                if agree(friend, fit, poses):
                    for loop in (friend, fit):
                        if not loop.is_sure:
                            loop.is_sure = True
                            sure.append(loop)
        self.recent += fits
        return sure

    def near_places(self, poses: np.ndarray, driven_m: list[float]) -> list[int]:
        # Check 1, and the nearest places first.
        new = len(poses) - 1
        near = []
        for old in range(new - SKIP_LAST + 1):
            away_m = math.dist(poses[old][:2], poses[new][:2])
            if away_m <= max(NEAR_M, possible_drift_m(driven_m[new] - driven_m[old])):
                near.append((away_m, old))
        return [old for _, old in sorted(near)[:MOST_TESTS]]
