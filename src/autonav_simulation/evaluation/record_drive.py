#!/usr/bin/env python3
# Writes one drive to a file: wheels, gyro, LiDAR and the true position from Webots.
# Every localization method can then be tested on exactly the same drive.
# It only listens, so it never moves the robot. Stop it with Ctrl+C.

import json
import math
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan

# The start of a recording must be still, so the gyro bias can be measured from it.
STILL_STEPS = 150

REPORT_PERIOD_S = 5.0


def to_seconds(stamp) -> float:
    # All sensors of one 32 ms simulation step share the same time.
    return round(stamp.sec + stamp.nanosec * 1e-9, 3)


def to_heading(rotation) -> float:
    return 2.0 * math.atan2(rotation.z, rotation.w)


class DriveRecorder(Node):
    def __init__(self) -> None:
        super().__init__("autonav_drive_recorder")
        self.path = Path(self.declare_parameter("recording_file", "").value)
        map_name = self.declare_parameter("map_name", "").value

        # Mode "x" refuses to replace an older recording.
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.file = self.path.open("x")

        # The first line names the map; every other line is one measurement.
        self.write({"map": map_name})
        self.counts = {"wheels": 0, "gyro": 0, "scan": 0, "truth": 0}

        # A long queue, so a short pause of the computer loses nothing.
        self.create_subscription(Odometry, "/odom", self.on_odom, 200)
        self.create_subscription(Imu, "/imu/data", self.on_imu, 200)
        self.create_subscription(LaserScan, "/scan", self.on_scan, 200)
        self.create_subscription(PoseStamped, "/ground_truth", self.on_truth, 200)
        self.create_timer(REPORT_PERIOD_S, self.report)
        print("Recording. Keep the robot still...", flush=True)

    def write(self, line: dict) -> None:
        self.file.write(json.dumps(line) + "\n")

    def record(self, kind: str, stamp, value) -> None:
        self.write({"t": to_seconds(stamp), kind: value})
        self.counts[kind] += 1

    def on_odom(self, message: Odometry) -> None:
        pose = message.pose.pose
        heading = to_heading(pose.orientation)
        self.record(
            "wheels", message.header.stamp, [pose.position.x, pose.position.y, heading]
        )
        if self.counts["wheels"] == STILL_STEPS:
            print("You can drive now. Press Ctrl+C here to finish.", flush=True)

    def on_imu(self, message: Imu) -> None:
        self.record("gyro", message.header.stamp, message.angular_velocity.z)

    def on_scan(self, message: LaserScan) -> None:
        scan = {
            "angle_min": message.angle_min,
            "angle_increment": message.angle_increment,
            "range_min": message.range_min,
            "range_max": message.range_max,
            # Millimetres are enough. JSON has no infinity, so "no echo" becomes null.
            "ranges": [round(r, 3) if math.isfinite(r) else None for r in message.ranges],
        }
        self.record("scan", message.header.stamp, scan)

    def on_truth(self, message: PoseStamped) -> None:
        pose = message.pose
        heading = to_heading(pose.orientation)
        self.record(
            "truth", message.header.stamp, [pose.position.x, pose.position.y, heading]
        )

    def report(self) -> None:
        print(", ".join(f"{kind} {n}" for kind, n in self.counts.items()), flush=True)
        if self.counts["wheels"] and not self.counts["truth"]:
            print(
                "WARNING: no true position. Build, reload distribution_center.wbt and "
                "restart the robot.",
                flush=True,
            )


def main() -> None:
    rclpy.init()
    recorder = None
    try:
        recorder = DriveRecorder()
        rclpy.spin(recorder)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if recorder is not None:
            recorder.file.close()
            print(f"Saved {recorder.path}", flush=True)
            recorder.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
