# Extended Kalman filter for the robot's pose, independent of ROS.
# A pose is x [m], y [m], heading [rad] on the map. P is a 3 x 3 table with our doubt:
# its diagonal holds the squared typical errors of x, y and heading.

import math

import numpy as np


def wrap(angle_rad: float) -> float:
    # Bring an angle into the range -pi to pi, so 179 and -179 degrees are 2 apart.
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def move_pose(pose: np.ndarray, distance: float, turn: float) -> np.ndarray:
    # x = x + distance * cos(middle), y = y + distance * sin(middle)
    x, y, heading = pose
    middle = heading + turn / 2.0
    return np.array(
        [
            x + distance * math.cos(middle),
            y + distance * math.sin(middle),
            wrap(heading + turn),
        ]
    )


def slopes(pose: np.ndarray, distance: float, turn: float) -> np.ndarray:
    # F: how a small mistake before the drive changes the pose after it.
    # The last column holds the straight lines that touch cos and sin at this heading.
    middle = pose[2] + turn / 2.0
    return np.array(
        [
            [1.0, 0.0, -distance * math.sin(middle)],
            [0.0, 1.0, distance * math.cos(middle)],
            [0.0, 0.0, 1.0],
        ]
    )


def motion_noise(
    distance: float, turn: float, q_position: float, q_heading: float, q_turn: float
) -> np.ndarray:
    # Q: the new doubt from this drive. Standing still adds nothing.
    position = q_position * abs(distance)
    heading = q_heading * abs(distance) + q_turn * abs(turn)
    return np.diag([position, position, heading])


def predict(
    pose: np.ndarray, P: np.ndarray, distance: float, turn: float, Q: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    # P = F P F^T + Q: carry the old doubt along, then add the new doubt.
    F = slopes(pose, distance, turn)
    return move_pose(pose, distance, turn), F @ P @ F.T + Q


def correct(
    pose: np.ndarray, P: np.ndarray, z: np.ndarray, R: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    # z is the pose the LiDAR measured, and R is its doubt.
    difference = z - pose
    difference[2] = wrap(difference[2])

    # K = P / (P + R), written for tables: how much to trust the LiDAR.
    K = P @ np.linalg.inv(P + R)

    new_pose = pose + K @ difference
    new_pose[2] = wrap(new_pose[2])
    return new_pose, (np.eye(3) - K) @ P
