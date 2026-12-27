import math

import numpy as np
import pytest

from ekf import correct, motion_noise, move_pose, predict, slopes


def test_one_round_matches_a_calculation_by_hand():
    # Start at (1, 2) facing 30 degrees and drive 1 m straight.
    P = np.diag([0.01, 0.01, 0.0025])
    Q = np.diag([0.002, 0.002, 0.0005])
    pose, P = predict(np.array([1.0, 2.0, math.radians(30)]), P, 1.0, 0.0, Q)
    assert pose == pytest.approx([1.866, 2.5, math.radians(30)], abs=1e-3)

    # The measurement pulls the pose part of the way and makes the filter surer.
    z = np.array([1.9, 2.46, math.radians(33)])
    corrected, P_after = correct(pose, P, z, np.diag([0.0025, 0.0025, 0.0009]))
    assert corrected[:2] == pytest.approx([1.892, 2.471], abs=1e-3)
    assert math.degrees(corrected[2]) == pytest.approx(32.1, abs=0.1)
    assert np.all(np.diag(P_after) < np.diag(P))


def test_slopes_match_tiny_changes_of_the_motion():
    pose, step = np.array([0.3, -0.2, 2.9]), 1e-6
    measured = [
        (move_pose(pose + step * axis, 0.4, 0.3) - move_pose(pose - step * axis, 0.4, 0.3))
        / (2 * step)
        for axis in np.eye(3)
    ]
    assert np.column_stack(measured) == pytest.approx(slopes(pose, 0.4, 0.3), abs=1e-6)


def test_headings_are_averaged_the_short_way_round():
    # Halfway between 179 and -179 degrees is 180, not 0.
    pose = np.array([0.0, 0.0, math.radians(179)])
    z = np.array([0.0, 0.0, math.radians(-179)])
    corrected, _ = correct(pose, np.eye(3), z, np.eye(3))
    assert abs(math.degrees(corrected[2])) == pytest.approx(180.0)


def test_standing_still_adds_no_doubt():
    assert not motion_noise(0.0, 0.0, 1.0, 1.0, 1.0).any()
