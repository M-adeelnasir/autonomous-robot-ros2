#!/usr/bin/env python3
# Follows the robot on the saved map with the particle filter and shows every guess in
# RViz on /particles. Everything else works as in localizer.py; run only one of them.
# With lost:=true it does not know the start and must find the robot by itself.

import rclpy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import LaserScan

from localizer import Localizer, describe
from particle_tracker import ParticleTracker
from scan_matcher import Pose


class ParticleLocalizer(Localizer):
    def __init__(self) -> None:
        super().__init__()
        self.was_found = False
        if self.lost:
            print("The robot is lost. Drive it, so that it can look around.", flush=True)

    def make_tracker(self) -> ParticleTracker:
        return ParticleTracker(self.saved_map, self.start, self.lost)

    def publish_place(self, scan: LaserScan) -> None:
        self.publish_particles(scan, self.tracker.filter.particles)

        # While guesses are spread out, their average may be a place where the robot
        # cannot be. Other programs get a position only once the guesses agree.
        self.was_found = self.was_found or self.tracker.filter.is_found
        if self.was_found:
            self.publish_correction(scan)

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
