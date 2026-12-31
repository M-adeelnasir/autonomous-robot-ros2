import math

import numpy as np
import pytest

from loop_finder import Loop, LoopFinder, agree, match_scans
from pose_graph import optimize, step_between, take_step
from slam import Scan, Slam

EQUAL = np.ones(3)


def corridor(steps, loop_trust, drive_trust=EQUAL):
    # Drives along x only, with one link that says "the last pose is the first one".
    poses = [np.zeros(3)]
    links = []
    for i, length in enumerate(steps):
        step = np.array([length, 0.0, 0.0])
        poses.append(take_step(poses[-1], step))
        links.append((i, i + 1, step, drive_trust))
    links.append((0, len(steps), np.zeros(3), loop_trust))
    return optimize(poses, links)[:, 0]


def test_mistake_is_shared_equally():
    # 2.1 + 2.1 - 1.9 - 1.9 = 0.4 m, shared by five links: 0.08 m each.
    x = corridor([2.1, 2.1, -1.9, -1.9], EQUAL)
    assert x == pytest.approx([0, 2.02, 4.04, 2.06, 0.08], abs=1e-6)


def test_a_link_with_more_trust_gives_way_less():
    # Typical errors of 10 cm for a drive and 2 cm for the LiDAR.
    x = corridor([2.1, 2.1, -1.9, -1.9], EQUAL / 0.02**2, EQUAL / 0.10**2)
    assert x[4] == pytest.approx(0.4 * 4 / 404, abs=1e-6)


def test_square_with_wrong_turns_is_closed():
    # Four times 2 m and a turn that reads 93 degrees instead of 90.
    step = np.array([2.0, 0.0, math.radians(93)])
    poses = [np.zeros(3)]
    for _ in range(4):
        poses.append(take_step(poses[-1], step))
    drive = 1 / np.array([0.1, 0.1, math.radians(3)]) ** 2
    loop = 1 / np.array([0.02, 0.02, math.radians(0.5)]) ** 2
    links = [(i, i + 1, step, drive) for i in range(4)] + [(0, 4, np.zeros(3), loop)]
    corners = optimize(poses, links)[:, :2]
    true = np.array([[0, 0], [2, 0], [2, 2], [0, 2], [0, 0]])
    assert corners == pytest.approx(true, abs=0.01)


# A room of 8 x 6 m with a box in one corner, so that no two sides look the same.
WALLS = [
    ((-2, -3), (6, -3)),
    ((6, -3), (6, 3)),
    ((6, 3), (-2, 3)),
    ((-2, 3), (-2, -3)),
    ((4, 1.5), (4, 3)),
    ((4, 1.5), (6, 1.5)),
]


def scan_from(pose, walls=WALLS) -> Scan:
    ranges = []
    for degree in range(360):
        angle = pose[2] + math.radians(degree)
        dx, dy = math.cos(angle), math.sin(angle)
        hits = [20.0]
        for (x1, y1), (x2, y2) in walls:
            ex, ey = x2 - x1, y2 - y1
            slant = dx * ey - dy * ex
            if abs(slant) > 1e-9:
                along = ((x1 - pose[0]) * ey - (y1 - pose[1]) * ex) / slant
                part = ((x1 - pose[0]) * dy - (y1 - pose[1]) * dx) / slant
                if along > 0 and 0 <= part <= 1:
                    hits.append(along)
        ranges.append(min(hits))
    return Scan(ranges, 0.0, math.radians(1), 0.1, 12.0)


def test_scans_are_matched_from_a_wrong_guess():
    old, new = np.array([0.0, 0.0, 0.0]), np.array([0.4, 0.2, 2.5])
    guess = step_between(old, new) + [0.3, -0.2, math.radians(10)]
    step, share, miss_m = match_scans(scan_from(old).points(), scan_from(new).points(), guess)
    assert step == pytest.approx(step_between(old, new), abs=0.01)
    assert share > 0.9 and miss_m < 0.02


def drive_and_return(drift_rad_per_m, too_long):
    # Out along x and back, with wheels that measure wrong. Returns SLAM and the truth.
    truth = [np.zeros(3)]
    for step in [(0.1, 0, 0)] * 30 + [(0, 0, math.pi / 18)] * 18 + [(0.1, 0, 0)] * 30:
        truth.append(take_step(truth[-1], np.array(step)))
    slam, odometry, kept = Slam(), np.zeros(3), []
    for i, pose in enumerate(truth):
        if i:
            step = step_between(truth[i - 1], pose)
            step[2] += drift_rad_per_m * step[0]
            step[0] *= too_long
            odometry = take_step(odometry, step)
        if slam.add_scan(odometry, scan_from(pose)) is not None:
            kept.append(pose)
    return slam, np.array(kept)


def errors(poses, truth):
    return np.hypot(*(poses - truth)[:, :2].T)


def test_slam_repairs_wheels_that_turn_wrong():
    slam, truth = drive_and_return(drift_rad_per_m=0.06, too_long=1.0)
    assert slam.loops
    assert errors(slam.without_loops(), truth).max() > 0.30
    assert errors(slam.poses, truth).max() < 0.05


def test_slam_repairs_wheels_that_measure_too_long():
    slam, truth = drive_and_return(drift_rad_per_m=0.0, too_long=1.05)
    assert errors(slam.without_loops(), truth).max() > 0.12
    assert errors(slam.poses, truth).max() < 0.05


def test_drive_without_return_changes_nothing():
    slam = Slam()
    for i in range(8):
        slam.add_scan((0.4 * i, 0.0, 0.0), scan_from((0.4 * i, 0.0, 0.0)))
    assert slam.loops == []
    assert slam.poses == pytest.approx(slam.without_loops())


def test_map_starts_where_odometry_is():
    # SLAM may start after the robot has already driven somewhere.
    slam = Slam()
    slam.add_scan((2.0, 1.0, 0.5), scan_from((0.0, 0.0, 0.0)))
    assert slam.place((2.0, 1.0, 0.5)) == pytest.approx([2.0, 1.0, 0.5])


def key_poses(distance_m):
    # A drive in small steps to a place this far from the start.
    count = 14
    poses = np.zeros((count, 3))
    poses[:, 0] = np.linspace(0.0, distance_m, count)
    return poses, poses[:, 0].tolist()


def find_all(poses, scans, driven_m):
    finder = LoopFinder()
    found = []
    for count in range(1, len(poses) + 1):
        found += finder.find(poses[:count], scans, driven_m)
    return found


def test_wrong_loop_is_refused_when_two_places_look_the_same():
    # The last places are really 5 m away, but the LiDAR sees exactly what it saw at the
    # start. The scans fit perfectly, yet 5 m of drift after 5 m of driving is impossible.
    poses, driven_m = key_poses(5.0)
    empty = np.empty((0, 2))
    scans = [scan_from(p).points() if i < 4 else empty for i, p in enumerate(poses)]
    for i in range(4):
        scans[-4 + i] = scans[i]
    assert match_scans(scans[3], scans[-1], np.zeros(3))[1] > 0.99
    assert find_all(poses, scans, driven_m) == []


def test_one_loop_without_a_friend_is_refused():
    poses, driven_m = key_poses(0.5)
    empty = np.empty((0, 2))
    scans = [scan_from(p).points() if i in (0, 12) else empty for i, p in enumerate(poses)]
    assert find_all(poses, scans, driven_m) == []

    # A second key pose that finds the old place too makes both loops sure.
    scans[13] = scan_from(poses[13]).points()
    assert {(l.old, l.new) for l in find_all(poses, scans, driven_m)} == {(0, 12), (0, 13)}


def test_loops_that_disagree_are_not_friends():
    poses, _ = key_poses(0.5)
    first = Loop(0, 12, step_between(poses[0], poses[12]))
    good = Loop(1, 13, step_between(poses[1], poses[13]))
    bad = Loop(1, 13, step_between(poses[1], poses[13]) + [0.5, 0.0, 0.0])
    assert agree(first, good, poses)
    assert not agree(first, bad, poses)
