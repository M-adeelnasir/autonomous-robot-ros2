# The localization methods that compare_methods.py tests, independent of ROS.
# Each method has the same three parts, so a new one only has to be added to METHODS:
#   move(step)   use the wheels and the gyro
#   see(points)  use one LiDAR scan
#   pose         where the method thinks the robot is on the map

import math

from drive_recording import DriveStep
from gyro_heading import GyroHeading
from heading_fusion import HeadingFusion
from pose_tracker import PoseTracker, add_poses
from saved_map import SavedMap
from scan_matcher import Pose

# Below these wheel speeds the robot counts as still, as in fused_odometry.py.
STILL_SPEED_M_S = 0.001
STILL_TURN_RAD_S = 0.001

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


METHODS = {
    "wheels only": WheelsOnly,
    "wheels + gyro": WheelsAndGyro,
    "scan matching": ScanMatching,
}
