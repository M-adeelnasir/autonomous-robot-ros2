#!/usr/bin/env python3
# Replays recorded drives through SLAM and scores the poses and the map against the true
# position from Webots. It needs neither Webots nor a running robot.
# For each drive it also saves a picture: the map without SLAM on the left, with SLAM on
# the right. Usage: slam_test.py <recording.jsonl> [more recordings]

import json
import math
import struct
import sys
import zlib
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from drive_recording import load_recording, points_of, with_worse_wheels
from map_file import OCCUPIED_FROM, to_grey
from methods import WheelsAndGyro, WheelsOnly
from occupancy_grid import OccupancyGridMap
from pose_graph import step_between
from slam import Scan, Slam, draw_map

# The same grid as in mapper.py.
RESOLUTION_M = 0.05
SIZE_CELLS = 200
ORIGIN_M = (-2.5, -5.0)

# A wall cell is right when the map drawn from the true positions has a wall this near.
RIGHT_M = 0.05


def load_scans(path: Path) -> list[dict]:
    with path.open() as file:
        return [json.loads(line)["scan"] for line in file if '"scan"' in line]


def replay(path: Path, odometry_class) -> tuple[Slam, np.ndarray]:
    recording = with_worse_wheels(load_recording(path))
    odometry = odometry_class(None, recording.start)
    slam = Slam(recording.start)
    scans = iter(load_scans(path))
    truth = []

    for step in recording.steps:
        odometry.move(step)
        if step.points is None:
            continue
        # A recording step has only every third beam, but the map needs the whole scan.
        raw = next(scan for scan in scans if points_of(scan) == step.points)
        ranges = [math.inf if r is None else r for r in raw["ranges"]]
        scan = Scan(
            ranges,
            raw["angle_min"],
            raw["angle_increment"],
            raw["range_min"],
            raw["range_max"],
        )
        if slam.add_scan(odometry.pose, scan) is not None:
            truth.append(step.truth)
    return slam, np.array(truth)


def draw(poses: np.ndarray, scans: list[Scan]) -> np.ndarray:
    grid = OccupancyGridMap(SIZE_CELLS, SIZE_CELLS, RESOLUTION_M, *ORIGIN_M)
    draw_map(grid, poses, scans)
    return np.array(grid.to_ros_data()).reshape(SIZE_CELLS, SIZE_CELLS)


def share_near(cells: np.ndarray, others: np.ndarray) -> float:
    # Which part of these wall cells has one of the others within RIGHT_M?
    a, b = np.argwhere(cells >= OCCUPIED_FROM), np.argwhere(others >= OCCUPIED_FROM)
    if not len(a) or not len(b):
        return 0.0
    squared = ((a[:, None] - b[None]) ** 2).sum(axis=2).min(axis=1)
    return float((np.sqrt(squared) * RESOLUTION_M <= RIGHT_M + 1e-9).mean())


def save_picture(path: Path, maps: list[np.ndarray]) -> None:
    # A small grey PNG, three pixels for each cell, top row first.
    grey = np.hstack([np.vectorize(to_grey)(cells)[::-1] for cells in maps])
    grey = grey.astype(np.uint8).repeat(3, axis=0).repeat(3, axis=1)
    height, width = grey.shape
    rows = b"".join(b"\0" + row.tobytes() for row in grey)

    def part(name: bytes, data: bytes) -> bytes:
        check = struct.pack(">I", zlib.crc32(name + data))
        return struct.pack(">I", len(data)) + name + data + check

    header = struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0)
    path.write_bytes(
        b"\x89PNG\r\n\x1a\n"
        + part(b"IHDR", header)
        + part(b"IDAT", zlib.compress(rows))
        + part(b"IEND", b"")
    )


def test(path: Path, odometry_class) -> str:
    slam, truth = replay(path, odometry_class)
    name = "wheels only" if odometry_class is WheelsOnly else "wheels + gyro"
    lines = [
        f"{path.stem}, worse {name}: {len(truth)} key poses, {len(slam.loops)} loops"
    ]

    true_map = draw(truth, slam.scans)
    maps = []
    for label, poses in (("without SLAM", slam.without_loops()), ("with SLAM", slam.poses)):
        off_cm = 100.0 * np.hypot(*(poses - truth)[:, :2].T)
        cells = draw(poses, slam.scans)
        maps.append(cells)
        lines.append(
            f"  {label:13} position off by {off_cm.mean():5.1f} cm on average, "
            f"{off_cm.max():5.1f} cm at worst | walls in the right place "
            f"{100 * share_near(cells, true_map):3.0f}%, walls found "
            f"{100 * share_near(true_map, cells):3.0f}%"
        )

    # A wrong loop would destroy the map, so show the worst one.
    worst_cm = max(
        (
            100.0
            * math.dist(
                loop.step[:2], step_between(truth[loop.old], truth[loop.new])[:2]
            )
            for loop in slam.loops
        ),
        default=0.0,
    )
    lines.append(f"  worst loop is off by {worst_cm:.1f} cm")

    picture = path.with_name(f"{path.stem}_slam_{name.replace(' + ', '_').replace(' ', '_')}.png")
    save_picture(picture, maps)
    lines.append(f"  picture, without SLAM left and with SLAM right: {picture}")
    return "\n".join(lines)


def main() -> None:
    paths = [Path(name) for name in sys.argv[1:]]
    if not paths:
        sys.exit("Usage: slam_test.py <recording.jsonl> [more recordings]")

    jobs = [(path, method) for path in paths for method in (WheelsOnly, WheelsAndGyro)]
    with ProcessPoolExecutor(4) as pool:
        for text in pool.map(test, *zip(*jobs)):
            print(text + "\n", flush=True)


if __name__ == "__main__":
    main()
