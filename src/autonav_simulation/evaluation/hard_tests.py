#!/usr/bin/env python3
# Tests the localization methods when something goes wrong: slipping wheels, a noisy LiDAR
# and a wrong start. The problems are added to one recorded drive, so every method meets
# exactly the same ones. It needs neither Webots nor a running robot.
# Usage: hard_tests.py <maps folder> <recording.jsonl>

import math
import os
import random
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np

from compare_methods import CLOSE_M, average, test_method
from drive_recording import DriveRecording, DriveStep, load_recording, with_worse_wheels
from methods import METHODS, Particles
from particle_filter import MANY, ParticleFilter, spread_everywhere
from saved_map import SavedMap
from scan_matcher import Pose

# Tests that run at the same time.
WORKERS = min(12, os.cpu_count() or 1)

# The wheels slip three times, each time for half a metre.
SLIP_STARTS_M = (2.0, 6.0, 10.0)
SLIP_LENGTH_M = 0.5

# A cheap LiDAR, and beams that end early on people or dust.
RANGE_NOISE_M = 0.05
BLOCKED_BEAMS = 0.3
SHORTEST_BEAM_M = 0.12

# Wrong starts: distance [m] and angle [degrees], in this many directions.
WRONG_STARTS = ((0.3, 10.0), (0.6, 30.0), (1.5, 90.0))
DIRECTIONS = 8
START_SECONDS = 20.0

# Each random problem is tried this often, with other random numbers.
TRIES = 3

# A start counts as corrected when position and heading are this close to the truth.
CLOSE_DEG = 5.0


class LostParticles(Particles):
    # The particle filter without a start: its guesses begin all over the map.
    def __init__(self, saved_map: SavedMap, start: Pose) -> None:
        super().__init__(saved_map, start)
        rng = np.random.default_rng(1)
        self.filter = ParticleFilter(
            saved_map, spread_everywhere(saved_map, MANY, rng), rng
        )


TESTED = {
    name: METHODS[name]
    for name in ("wheels + gyro", "scan matching", "EKF", "particle filter")
}


def slipping(recording: DriveRecording, factor: float) -> DriveRecording:
    # While slipping, the wheels report factor x the real distance.
    steps = []
    driven_m = 0.0
    for step in recording.steps:
        slips = any(s <= driven_m < s + SLIP_LENGTH_M for s in SLIP_STARTS_M)
        driven_m += abs(step.forward_m)
        steps.append(replace(step, forward_m=step.forward_m * factor) if slips else step)
    return replace(recording, steps=steps)


def noisy_step(
    step: DriveStep, noise_m: float, blocked: float, chance: random.Random
) -> DriveStep:
    if step.points is None:
        return step
    points = []
    for x_m, y_m in step.points:
        range_m = math.hypot(x_m, y_m)
        measured_m = max(SHORTEST_BEAM_M, range_m + chance.gauss(0.0, noise_m))
        if chance.random() < blocked:
            measured_m = chance.uniform(SHORTEST_BEAM_M, range_m)
        points.append((x_m * measured_m / range_m, y_m * measured_m / range_m))
    return replace(step, points=points)


def noisy(
    recording: DriveRecording, noise_m: float, blocked: float, seed: int
) -> DriveRecording:
    chance = random.Random(seed)
    steps = [noisy_step(step, noise_m, blocked, chance) for step in recording.steps]
    return replace(recording, steps=steps)


PROBLEMS = {
    "no extra problem": lambda drive, seed: drive,
    "wheels spin: they report 2 x the distance": lambda drive, seed: slipping(drive, 2.0),
    "robot slides: the wheels report nothing": lambda drive, seed: slipping(drive, 0.0),
    "LiDAR noise of 5 cm": lambda drive, seed: noisy(drive, RANGE_NOISE_M, 0.0, seed),
    "LiDAR noise and 30% blocked beams": lambda drive, seed: noisy(
        drive, RANGE_NOISE_M, BLOCKED_BEAMS, seed
    ),
}
RANDOM_PROBLEMS = {"LiDAR noise of 5 cm", "LiDAR noise and 30% blocked beams"}


def load(path: Path, maps_dir: Path) -> tuple[DriveRecording, SavedMap]:
    recording = with_worse_wheels(load_recording(path))
    return recording, SavedMap(maps_dir / f"{recording.map_name}.yaml")


def try_problem(
    path: Path, maps_dir: Path, problem: str, name: str, seed: int
) -> tuple[float, float, float]:
    recording, saved_map = load(path, maps_dir)
    recording = PROBLEMS[problem](recording, seed)
    method = TESTED[name](saved_map, recording.start)
    errors_m, _, _ = test_method(method, recording)
    return average(errors_m), max(errors_m), errors_m[-1]


def try_start(
    path: Path, maps_dir: Path, method_class, wrong_m: float, wrong_deg: float, number: int
) -> bool:
    recording, saved_map = load(path, maps_dir)
    x_m, y_m, heading = recording.start
    direction = 2.0 * math.pi * number / DIRECTIONS
    side = 1.0 if number % 2 == 0 else -1.0
    start = (
        x_m + wrong_m * math.cos(direction),
        y_m + wrong_m * math.sin(direction),
        heading + side * math.radians(wrong_deg),
    )

    # The first part of the drive is enough to see whether the method recovers.
    seconds = 0.0
    steps = []
    for step in recording.steps:
        seconds += step.elapsed_s
        if seconds > START_SECONDS:
            break
        steps.append(step)

    method = method_class(saved_map, start)
    errors_m, errors_deg, _ = test_method(method, replace(recording, steps=steps))
    return errors_m[-1] < CLOSE_M and errors_deg[-1] < CLOSE_DEG


def main() -> None:
    if len(sys.argv) != 3:
        sys.exit("Usage: hard_tests.py <maps folder> <recording.jsonl>")
    maps_dir, path = Path(sys.argv[1]), Path(sys.argv[2])
    print(f"{path.stem}, with worse wheels in every test. This takes a few minutes.")

    with ProcessPoolExecutor(max_workers=WORKERS) as pool:
        results = {
            (problem, name): [
                pool.submit(try_problem, path, maps_dir, problem, name, seed)
                for seed in range(TRIES if problem in RANDOM_PROBLEMS else 1)
            ]
            for problem in PROBLEMS
            for name in TESTED
        }
        # Without a start, nothing can be wrong about it, so one size is enough.
        starters = {name: TESTED[name] for name in list(TESTED)[1:]}
        starters["particles, no start"] = LostParticles
        starts = {
            (wrong, name): [
                pool.submit(try_start, path, maps_dir, method, *wrong, number)
                for number in range(DIRECTIONS)
            ]
            for wrong in WRONG_STARTS
            for name, method in starters.items()
        }

        for problem in PROBLEMS:
            print(f"\n{problem}\n{'method':<20} {'average':>10} {'worst':>10} {'at end':>10}")
            for name in TESTED:
                tries = [test.result() for test in results[problem, name]]
                mean_m, worst_m, end_m = zip(*tries)
                print(
                    f"{name:<20} {average(mean_m) * 100:7.1f} cm {max(worst_m) * 100:7.1f} cm "
                    f"{max(end_m) * 100:7.1f} cm",
                    flush=True,
                )

        print(f"\nwrong start: how often the method was right after {START_SECONDS:.0f} s")
        print(f"{'method':<20}" + "".join(f"{m:>8.1f} m {d:3.0f} deg" for m, d in WRONG_STARTS))
        for name in starters:
            counts = [sum(t.result() for t in starts[wrong, name]) for wrong in WRONG_STARTS]
            print(f"{name:<20}" + "".join(f"{c:>12} of {DIRECTIONS}" for c in counts), flush=True)


if __name__ == "__main__":
    main()
