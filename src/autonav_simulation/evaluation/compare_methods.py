#!/usr/bin/env python3
# Replays recorded drives through every localization method and scores each one
# against the true position from Webots. It needs neither Webots nor a running robot.
# Usage: compare_methods.py <maps folder> <recording.jsonl> [more recordings]

import math
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from drive_recording import DriveRecording, load_recording, with_worse_wheels
from methods import METHODS
from pose_tracker import wrap_angle
from saved_map import SavedMap

# Tests that run at the same time. A few, so they hardly slow each other down.
WORKERS = 4


def average(values: list[float]) -> float:
    return sum(values) / len(values)


def test_method(method, recording: DriveRecording) -> tuple[list, list, list]:
    errors_m, errors_deg, times_ms = [], [], []
    spent_s = 0.0

    for step in recording.steps:
        started = time.perf_counter()
        method.move(step)
        if step.points is not None:
            method.see(step.points)
        spent_s += time.perf_counter() - started

        # Score every method at the same moments: just after each LiDAR scan.
        if step.points is not None:
            x_m, y_m, heading = method.pose
            true_x_m, true_y_m, true_heading = step.truth
            errors_m.append(math.hypot(x_m - true_x_m, y_m - true_y_m))
            errors_deg.append(abs(math.degrees(wrap_angle(heading - true_heading))))
            times_ms.append(spent_s * 1000.0)
            spent_s = 0.0

    if not errors_m:
        raise ValueError("The recording has no LiDAR scans.")
    return errors_m, errors_deg, times_ms


def compare(path: Path, maps_dir: Path, worse_wheels: bool) -> str:
    recording = load_recording(path)
    wheels = "wheels as recorded"
    if worse_wheels:
        recording = with_worse_wheels(recording)
        wheels = "worse wheels, like a cheap real robot"
    saved_map = SavedMap(maps_dir / f"{recording.map_name}.yaml")

    steps = recording.steps
    seconds = sum(step.elapsed_s for step in steps)
    metres = sum(abs(step.forward_m) for step in steps)
    scans = sum(step.points is not None for step in steps)
    lines = [
        f"\n{path.stem}, {wheels}: {metres:.1f} m in {seconds:.0f} s, {scans} scans, "
        f"map {recording.map_name}, {recording.skipped} incomplete moments skipped",
        f"{'method':<15} {'average':>9} {'worst':>9} {'at end':>9} "
        f"{'heading':>9} {'time/scan':>10}",
    ]

    for name, method_class in METHODS.items():
        # Every method starts from the same, true pose.
        method = method_class(saved_map, recording.start)
        errors_m, errors_deg, times_ms = test_method(method, recording)
        lines.append(
            f"{name:<15} {average(errors_m) * 100:6.1f} cm {max(errors_m) * 100:6.1f} cm "
            f"{errors_m[-1] * 100:6.1f} cm {average(errors_deg):5.2f} deg "
            f"{average(times_ms):7.2f} ms"
        )
    return "\n".join(lines)


def main() -> None:
    if len(sys.argv) < 3:
        sys.exit("Usage: compare_methods.py <maps folder> <recording.jsonl> ...")

    maps_dir = Path(sys.argv[1])
    with ProcessPoolExecutor(max_workers=WORKERS) as pool:
        tests = [
            pool.submit(compare, Path(recording), maps_dir, worse_wheels)
            for recording in sys.argv[2:]
            for worse_wheels in (False, True)
        ]
        for test in tests:
            print(test.result(), flush=True)


if __name__ == "__main__":
    main()
