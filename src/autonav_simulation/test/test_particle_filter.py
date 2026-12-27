import math
from pathlib import Path

import numpy as np
import pytest

from particle_filter import (
    FEW,
    MANY,
    ParticleFilter,
    estimate,
    move,
    resample,
    spread_everywhere,
    useful,
    weigh,
)
from saved_map import SavedMap
from scan_matcher import average_miss

MAPS = Path(__file__).resolve().parents[3] / "maps"


@pytest.fixture(scope="module")
def saved_map():
    return SavedMap(MAPS / "distribution_center.yaml")


def points_seen_from(saved_map, pose, count=120, reach_m=4.0):
    # A simple scan: some of the map's wall cells near the robot, as the robot sees them.
    cells = (np.array(saved_map.walls) + 0.5) * saved_map.resolution_m
    away = cells + [saved_map.origin_x_m - pose[0], saved_map.origin_y_m - pose[1]]
    away = away[np.hypot(*away.T) < reach_m]
    away = away[np.linspace(0, len(away) - 1, count).astype(int)]
    cos, sin = math.cos(pose[2]), math.sin(pose[2])
    return [(x * cos + y * sin, y * cos - x * sin) for x, y in away.tolist()]


def test_weights_match_a_calculation_by_hand():
    weights = weigh(np.array([0.02, 0.05, 0.10]), 0.05)
    assert weights == pytest.approx([0.554, 0.364, 0.081], abs=1e-3)


def test_copies_are_weight_times_number_of_guesses():
    guesses = np.array([[2.0, 0, 0], [3.0, 0, 0], [5.0, 0, 0], [9.0, 0, 0]])
    chosen = resample(
        guesses, np.array([0.5, 0.25, 0.25, 0.0]), 4, np.random.default_rng(0)
    )
    assert chosen[:, 0].tolist() == [2.0, 2.0, 3.0, 5.0]


def test_useful_guesses():
    assert useful(np.full(5, 0.2)) == pytest.approx(5.0)
    assert useful(np.array([1.0, 0.0, 0.0])) == pytest.approx(1.0)


def test_estimate_averages_headings_the_short_way_round():
    guesses = np.array([[1.0, 0.0, math.radians(179)], [3.0, 0.0, math.radians(-179)]])
    x, _, heading = estimate(guesses, np.array([0.5, 0.5]))
    assert x == pytest.approx(2.0)
    assert abs(math.degrees(heading)) == pytest.approx(180.0)


def test_standing_still_moves_no_guess():
    guesses = np.array([[1.0, 2.0, 0.5]])
    assert np.array_equal(move(guesses, 0.0, 0.0, np.random.default_rng(0)), guesses)


def test_misses_equal_the_scan_matcher(saved_map):
    rng = np.random.default_rng(0)
    guesses = spread_everywhere(saved_map, 20, rng)
    points = points_seen_from(saved_map, (0.5, 0.0, 0.3))
    expected = [average_miss(saved_map, points, tuple(g)) for g in guesses.tolist()]
    fast = ParticleFilter(saved_map, guesses, rng).misses(points)
    assert fast == pytest.approx(expected)


@pytest.mark.parametrize("start", [(0.0, 0.0, 0.0), (0.6, 1.3, 2.0)])
def test_lost_robot_is_found_while_it_turns(saved_map, start):
    rng = np.random.default_rng(1)
    particles = ParticleFilter(saved_map, spread_everywhere(saved_map, MANY, rng), rng)
    x, y, heading = start
    turn = math.radians(5.0)
    for _ in range(72):
        heading += turn
        particles.move(0.0, turn)
        particles.see(points_seen_from(saved_map, (x, y, heading)))

    found_x, found_y, found_heading = particles.pose
    assert particles.is_found and len(particles.particles) == FEW
    assert math.hypot(found_x - x, found_y - y) < 0.05
    assert math.cos(found_heading - heading) > math.cos(math.radians(2.0))
