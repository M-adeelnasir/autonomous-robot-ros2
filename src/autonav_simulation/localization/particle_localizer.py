#!/usr/bin/env python3
# Follows the robot on the saved map with the particle filter and shows every guess in
# RViz on /particles. Everything else works as in localizer.py; run only one of them.
# With lost:=true it does not know the start and must find the robot by itself.

import math

import numpy as np
import rclpy
from geometry_msgs.msg import Pose as PoseMessage
from geometry_msgs.msg import PoseArray
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import LaserScan

from localizer import Localizer, describe
from particle_filter import (
    FEW,
    MANY,
    ParticleFilter,
    spread_around,
    spread_everywhere,
)
from pose_tracker import MAX_MISS_M, add_poses, reverse_pose, wrap_angle
from saved_map import SavedMap
from scan_matcher import Pose

# RViz gets at most this many arrows, because drawing all 10000 would be slow.
SHOWN = 2000


class ParticleTracker:
    # Has the same parts as PoseTracker, so the localizer can use it instead.
    def __init__(self, saved_map: SavedMap, start: Pose, lost: bool) -> None:
        rng = np.random.default_rng()
        if lost:
            particles = spread_everywhere(saved_map, MANY, rng)
        else:
            particles = spread_around(start, FEW, rng)
        self.filter = ParticleFilter(saved_map, particles, rng)
        self.correction = start
        self.last_odometry = None

    def update(
        self, points: list[tuple[float, float]], odometry: Pose
    ) -> tuple[Pose, float, bool]:
        # 1. How far did the robot drive and turn since the last scan?
        if self.last_odometry is not None:
            x_before, y_before, heading_before = self.last_odometry
            turn = wrap_angle(odometry[2] - heading_before)
            middle = heading_before + turn / 2.0
            distance = (odometry[0] - x_before) * math.cos(middle) + (
                odometry[1] - y_before
            ) * math.sin(middle)
            self.filter.move(distance, turn)
        self.last_odometry = odometry

        # 2. Let the scan decide which guesses survive.
        self.filter.see(points)

        # 3. Remember where odometry lies on the map, as PoseTracker does.
        pose = self.filter.pose
        self.correction = add_poses(pose, reverse_pose(odometry))
        miss_m = self.filter.best_miss_m
        return pose, miss_m, miss_m <= MAX_MISS_M


class ParticleLocalizer(Localizer):
    def __init__(self) -> None:
        super().__init__()
        lost = self.declare_parameter("lost", False).value
        self.tracker = ParticleTracker(self.saved_map, self.tracker.correction, lost)
        self.was_found = False
        self.publisher = self.create_publisher(PoseArray, "/particles", 10)
        if lost:
            print("The robot is lost. Drive it, so that it can look around.", flush=True)

    def publish_correction(self, scan: LaserScan) -> None:
        self.publish_particles(scan)

        # While guesses are spread out, their average may be a place where the robot
        # cannot be. Other programs get a position only once the guesses agree.
        self.was_found = self.was_found or self.tracker.filter.is_found
        if self.was_found:
            super().publish_correction(scan)

    def publish_particles(self, scan: LaserScan) -> None:
        particles = self.tracker.filter.particles
        step = math.ceil(len(particles) / SHOWN)

        message = PoseArray()
        message.header.stamp = scan.header.stamp
        message.header.frame_id = "map"
        for x_m, y_m, heading in particles[::step].tolist():
            pose = PoseMessage()
            pose.position.x = x_m
            pose.position.y = y_m
            pose.orientation.z = math.sin(heading / 2.0)
            pose.orientation.w = math.cos(heading / 2.0)
            message.poses.append(pose)
        self.publisher.publish(message)

    def report(
        self, odometry: Pose, pose: Pose, miss_m: float, accepted: bool
    ) -> None:
        particles = self.tracker.filter
        state = "FOUND" if particles.is_found else "NOT SURE YET"
        note = "" if accepted else " | THE SCAN FITS NO GUESS"
        print(
            f"{state:<12} | {len(particles.particles):5} guesses, spread "
            f"{particles.spread_m:4.2f} m | On map {describe(pose)} | "
            f"best miss={miss_m * 100:.1f} cm{note}",
            flush=True,
        )


def main() -> None:
    rclpy.init()
    localizer = None
    try:
        localizer = ParticleLocalizer()
        rclpy.spin(localizer)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if localizer is not None:
            localizer.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
