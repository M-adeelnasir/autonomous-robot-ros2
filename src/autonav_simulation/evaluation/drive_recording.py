# Loads a recorded drive and turns it into small steps, independent of ROS.
# A pose is (x [m], y [m], heading [rad]).

import json
import math
import random
from dataclasses import dataclass, replace
from pathlib import Path

from pose_tracker import wrap_angle
from scan_matcher import Pose, scan_to_points

# Wheel mistakes of a cheap real robot. These are chosen values, not measured ones.
# Webots wheels hardly ever slip, which would make the wheels look far too good.
DISTANCE_ERROR = 0.03  # every distance reads 3% too long
DRIFT_RAD_PER_M = 0.03  # unequal wheels: about 1.7 degrees of false turn per metre
RANDOM_ERROR = 0.10  # each small step is off by about 10%, in either direction


@dataclass
class DriveStep:
    # What the robot measured since the step before.
    elapsed_s: float
    forward_m: float
    wheel_turn_rad: float
    gyro_rad_s: float

    # Where LiDAR beams ended, seen from the robot; None when there was no new scan.
    points: list[tuple[float, float]] | None

    # Where Webots says the robot really is. Only the scoring may look at this.
    truth: Pose


@dataclass
class DriveRecording:
    map_name: str
    start: Pose
    steps: list[DriveStep]
    skipped: int


def points_of(scan: dict) -> list[tuple[float, float]]:
    ranges = [math.inf if r is None else r for r in scan["ranges"]]
    return scan_to_points(
        ranges,
        scan["angle_min"],
        scan["angle_increment"],
        scan["range_min"],
        scan["range_max"],
    )


def load_recording(path: Path) -> DriveRecording:
    with path.open() as file:
        map_name = json.loads(next(file))["map"]

        # Collect the measurements that belong to the same moment.
        moments: dict[float, dict] = {}
        for line in file:
            measurement = json.loads(line)
            moments.setdefault(measurement.pop("t"), {}).update(measurement)

    # The first and last moments may be incomplete, because recording cut them off.
    needed = {"wheels", "gyro", "truth"}
    times = [t for t in sorted(moments) if needed <= moments[t].keys()]
    if len(times) < 2:
        raise ValueError(f"{path} has no complete measurements.")

    steps = []
    for before_s, now_s in zip(times, times[1:]):
        now = moments[now_s]
        x_before, y_before, yaw_before = moments[before_s]["wheels"]
        x_now, y_now, yaw_now = now["wheels"]

        # Turn the change in wheel position back into "drove this far, turned this much".
        turn = wrap_angle(yaw_now - yaw_before)
        middle = yaw_before + turn / 2.0
        forward = (x_now - x_before) * math.cos(middle) + (
            y_now - y_before
        ) * math.sin(middle)

        steps.append(
            DriveStep(
                elapsed_s=now_s - before_s,
                forward_m=forward,
                wheel_turn_rad=turn,
                gyro_rad_s=now["gyro"],
                points=points_of(now["scan"]) if "scan" in now else None,
                truth=tuple(now["truth"]),
            )
        )

    return DriveRecording(
        map_name=map_name,
        start=tuple(moments[times[0]]["truth"]),
        steps=steps,
        skipped=len(moments) - len(times),
    )


def with_worse_wheels(recording: DriveRecording) -> DriveRecording:
    # The same drive, seen through worse wheels. LiDAR, gyro and truth stay the same.
    # The fixed seed gives every method, and every run, exactly the same mistakes.
    chance = random.Random(1)
    steps = []
    for step in recording.steps:
        forward = step.forward_m * (1.0 + DISTANCE_ERROR + chance.gauss(0, RANDOM_ERROR))
        turn = step.wheel_turn_rad * (1.0 + chance.gauss(0, RANDOM_ERROR))
        turn += DRIFT_RAD_PER_M * abs(step.forward_m)
        steps.append(replace(step, forward_m=forward, wheel_turn_rad=turn))
    return replace(recording, steps=steps)
