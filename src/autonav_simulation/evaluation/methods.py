# The localization methods that compare_methods.py tests, independent of ROS.
# Each method has the same three parts, so a new one only has to be added to METHODS:
#   move(step)   use the wheels and the gyro
#   see(points)  use one LiDAR scan
#   pose         where the method thinks the robot is on the map

import math

import numpy as np

from drive_recording import DriveStep
from ekf import correct, motion_noise, predict
from gyro_heading import GyroHeading
from heading_fusion import HeadingFusion
from particle_filter import FEW, ParticleFilter, spread_around
from pose_tracker import MAX_MISS_M, PoseTracker, add_poses
from saved_map import SavedMap
from scan_matcher import Pose, find_pose

# Below these wheel speeds the robot counts as still, as in fused_odometry.py.
STILL_SPEED_M_S = 0.001
STILL_TURN_RAD_S = 0.001

# EKF, first P: the robot starts at home, within about 2 cm, 2 cm and 2 degrees.
FIRST_P = np.diag([0.02**2, 0.02**2, math.radians(2.0) ** 2])

# EKF, Q: doubt that driving adds. The "turns" recording gave values ten times smaller;
# the extra room is for wheels that slip or push against something.
Q_POSITION = 2e-3  # [m^2] for each metre: about 4.5 cm after 1 m
Q_HEADING = 1e-4  # [rad^2] for each metre: about 0.6 degrees after 1 m
Q_TURN = 1e-4  # [rad^2] for each radian turned

# EKF, R: doubt of one scan match. Measured on the same recording: 2 cm, 2 cm and 0.003 rad.
# Scans that follow each other make the same mistake, because the map has 5 cm cells. Ten of
# them are therefore not ten separate opinions, so each one counts for a tenth.
R = 10.0 * np.diag([0.02**2, 0.02**2, 0.003**2])


def drive_on(pose: Pose, forward_m: float, turn_rad: float) -> Pose:
    # The heading halfway through the turn is the best direction for a small step.
    middle = pose[2] + turn_rad / 2.0
    return (
        pose[0] + forward_m * math.cos(middle),
        pose[1] + forward_m * math.sin(middle),
        pose[2] + turn_rad,
    )


class WheelsOnly:
    def __init__(self, saved_map: SavedMap, start: Pose) -> None:
        self.pose = start

    def move(self, step: DriveStep) -> None:
        self.pose = drive_on(self.pose, step.forward_m, step.wheel_turn_rad)

    def see(self, points: list[tuple[float, float]]) -> None:
        pass


class WheelsAndGyro:
    # The same calculation as fused_odometry.py, which runs on the robot.
    def __init__(self, saved_map: SavedMap, start: Pose) -> None:
        self.pose = start
        self.gyro = GyroHeading()
        self.fusion = HeadingFusion(start[2])

    def turn(self, step: DriveStep) -> float:
        is_still = (
            abs(step.forward_m / step.elapsed_s) < STILL_SPEED_M_S
            and abs(step.wheel_turn_rad / step.elapsed_s) < STILL_TURN_RAD_S
        )
        heading_before = self.gyro.corrected_heading_rad
        was_calibrated = self.gyro.is_calibrated
        self.gyro.update(step.gyro_rad_s, step.elapsed_s, is_still)
        gyro_turn = self.gyro.corrected_heading_rad - heading_before

        # Until the gyro bias is known, only the wheels can be trusted.
        if not was_calibrated:
            return step.wheel_turn_rad
        return self.fusion.update(gyro_turn, step.wheel_turn_rad, step.elapsed_s)

    def move(self, step: DriveStep) -> None:
        self.pose = drive_on(self.pose, step.forward_m, self.turn(step))

    def see(self, points: list[tuple[float, float]]) -> None:
        pass


class ScanMatching:
    # What localizer.py does on the robot today: odometry corrected by scan matching.
    def __init__(self, saved_map: SavedMap, start: Pose) -> None:
        self.odometry = WheelsAndGyro(saved_map, (0.0, 0.0, 0.0))
        self.tracker = PoseTracker(saved_map, start)

    @property
    def pose(self) -> Pose:
        return add_poses(self.tracker.correction, self.odometry.pose)

    def move(self, step: DriveStep) -> None:
        self.odometry.move(step)

    def see(self, points: list[tuple[float, float]]) -> None:
        self.tracker.update(points, self.odometry.pose)


class Ekf:
    # Wheels and gyro predict the pose; scan matching corrects it.
    def __init__(self, saved_map: SavedMap, start: Pose) -> None:
        self.saved_map = saved_map
        self.odometry = WheelsAndGyro(saved_map, start)
        self.state = np.array(start)
        self.P = FIRST_P

    @property
    def pose(self) -> Pose:
        # Plain numbers: the map search is twice as slow with numpy ones.
        return tuple(self.state.tolist())

    def move(self, step: DriveStep) -> None:
        turn = self.odometry.turn(step)
        Q = motion_noise(step.forward_m, turn, Q_POSITION, Q_HEADING, Q_TURN)
        self.state, self.P = predict(self.state, self.P, step.forward_m, turn, Q)

    def see(self, points: list[tuple[float, float]]) -> None:
        # The prediction is also the starting guess for the search on the map.
        if not points:
            return
        z, miss_m = find_pose(self.saved_map, points, self.pose)

        # A scan that does not fit the map says nothing useful, so only predict.
        if miss_m <= MAX_MISS_M:
            self.state, self.P = correct(self.state, self.P, np.array(z), R)


class Particles:
    # Wheels and gyro move 500 guesses; the LiDAR decides which ones survive.
    def __init__(self, saved_map: SavedMap, start: Pose) -> None:
        # The fixed seed gives the same random numbers, so the same result, every time.
        rng = np.random.default_rng(1)
        self.filter = ParticleFilter(saved_map, spread_around(start, FEW, rng), rng)
        self.odometry = WheelsAndGyro(saved_map, start)

    @property
    def pose(self) -> Pose:
        return self.filter.pose

    def move(self, step: DriveStep) -> None:
        self.filter.move(step.forward_m, self.odometry.turn(step))

    def see(self, points: list[tuple[float, float]]) -> None:
        self.filter.see(points)


METHODS = {
    "wheels only": WheelsOnly,
    "wheels + gyro": WheelsAndGyro,
    "scan matching": ScanMatching,
    "EKF": Ekf,
    "particle filter": Particles,
}
