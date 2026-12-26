#!/usr/bin/env python3
# Finds the robot once on the saved map, prints the answer and stops.
# It gives the search a wrong starting guess on purpose, to show that the LiDAR
# and the map can correct it. It only reads data and never moves the robot.

import math
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from saved_map import SavedMap
from scan_matcher import average_miss, find_pose, scan_to_points

# The mistake added to the odometry pose: x + 30 cm, y - 20 cm, 15 degrees to the left.
MISTAKE = (0.30, -0.20, math.radians(15.0))


class RobotLocator(Node):
    def __init__(self) -> None:
        super().__init__("autonav_locator")

        default_path = Path.home() / "autonav_ws" / "maps" / "warehouse.yaml"
        map_file = Path(
            self.declare_parameter("map_file", str(default_path)).value
        ).expanduser()
        self.saved_map = SavedMap(map_file)
        print(f"Loaded {map_file} with {len(self.saved_map.walls)} wall cells.")

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.scan = None
        self.done = False
        self.create_subscription(LaserScan, "/scan", self.on_scan, 10)
        self.create_timer(0.1, self.locate)
        print("Waiting for a scan...", flush=True)

    def on_scan(self, scan: LaserScan) -> None:
        # Keep one scan until the robot pose for the same moment has arrived.
        if self.scan is None:
            self.scan = scan

    def locate(self) -> None:
        if self.scan is None or self.done:
            return

        scan = self.scan
        stamp = Time.from_msg(scan.header.stamp)
        if not self.tf_buffer.can_transform("odom", scan.header.frame_id, stamp):
            # This scan may be older than the first pose we heard; try a new one.
            self.scan = None
            return

        # The map was drawn in the odom frame, so odometry is a pose on the map.
        transform = self.tf_buffer.lookup_transform(
            "odom", scan.header.frame_id, stamp
        ).transform
        odometry = (
            transform.translation.x,
            transform.translation.y,
            2.0 * math.atan2(transform.rotation.z, transform.rotation.w),
        )
        guess = tuple(value + error for value, error in zip(odometry, MISTAKE))

        points = scan_to_points(
            scan.ranges,
            scan.angle_min,
            scan.angle_increment,
            scan.range_min,
            scan.range_max,
        )
        found, miss_m = find_pose(self.saved_map, points, guess)

        self.show("Odometry", odometry, average_miss(self.saved_map, points, odometry))
        self.show("Wrong guess", guess, average_miss(self.saved_map, points, guess))
        self.show("Found by LiDAR", found, miss_m)
        self.done = True

    def show(self, name: str, pose: tuple[float, float, float], miss_m: float) -> None:
        x_m, y_m, heading = pose

        # Keep the heading between -180 and 180 degrees.
        degrees = math.degrees(math.atan2(math.sin(heading), math.cos(heading)))
        print(
            f"{name:<15} x={x_m:6.2f} m | y={y_m:6.2f} m | "
            f"heading={degrees:7.1f} deg | average miss={miss_m * 100:5.1f} cm",
            flush=True,
        )


def main() -> None:
    rclpy.init()
    locator = None
    try:
        locator = RobotLocator()
        while rclpy.ok() and not locator.done:
            rclpy.spin_once(locator)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if locator is not None:
            locator.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
