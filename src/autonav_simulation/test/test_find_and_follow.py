import math

import pytest

from find_and_follow import LOST_SCANS, FindAndFollow
from test_particle_filter import points_seen_from, saved_map  # noqa: F401

HOME = (0.0, 0.0, 0.0)
ELSEWHERE = (0.6, 1.3, 2.0)


def test_kidnapped_robot_is_noticed_and_found(saved_map):  # noqa: F811
    tracker = FindAndFollow(saved_map, HOME, seed=1)
    at_home = points_seen_from(saved_map, HOME)
    for _ in range(3):
        tracker.update(at_home, HOME)
    assert not tracker.is_lost

    # Somebody carries the robot away. Its wheels do not turn, so odometry stays the same.
    elsewhere = points_seen_from(saved_map, ELSEWHERE)
    for _ in range(LOST_SCANS):
        assert not tracker.is_lost
        tracker.update(elsewhere, HOME)
    assert tracker.is_lost

    # It turns once on the spot and finds its new place.
    turn = math.radians(5.0)
    for step in range(1, 73):
        heading = ELSEWHERE[2] + step * turn
        points = points_seen_from(saved_map, (*ELSEWHERE[:2], heading))
        pose, _, _ = tracker.update(points, (0.0, 0.0, step * turn))
    assert not tracker.is_lost
    assert pose[:2] == pytest.approx(ELSEWHERE[:2], abs=0.05)
    assert math.cos(pose[2] - heading) > math.cos(math.radians(2.0))


def test_a_few_bad_scans_are_not_a_kidnapping(saved_map):  # noqa: F811
    tracker = FindAndFollow(saved_map, HOME)
    bad = points_seen_from(saved_map, ELSEWHERE)
    good = points_seen_from(saved_map, HOME)
    for points in ([bad] * (LOST_SCANS - 1) + [good]) * 2:
        tracker.update(points, HOME)
    assert not tracker.is_lost
