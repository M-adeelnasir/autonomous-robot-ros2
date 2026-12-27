#!/usr/bin/env python3
# Follows the robot on the saved map while it drives.
# Publishes the saved map on /map and the odometry correction as map -> odom in TF.
# When somebody moves the robot, it searches the whole map for it, see find_and_follow.py.
# With lost:=true it does not know the start and searches first.
# Do not run the mapper at the same time, because it also publishes /map.

import math
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Pose as PoseMessage
from geometry_msgs.msg import PoseArray, TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

from find_and_follow import FindAndFollow
from saved_map import SavedMap
from scan_matcher import scan_to_points

REPORT_PERIOD_S = 1.0

# RViz gets at most this many arrows, because drawing all 10000 would be slow.
SHOWN = 2000


def describe(pose: tuple[float, float, float]) -> str:
    x_m, y_m, heading = pose
    return f"x={x_m:5.2f} y={y_m:5.2f} heading={math.degrees(heading):6.1f}"


class Localizer(Node):
    def __init__(self) -> None:
        super().__init__("autonav_localizer")

        default_path = Path.home() / "autonav_ws" / "maps" / "warehouse.yaml"
        map_file = Path(
            self.declare_parameter("map_file", str(default_path)).value
        ).expanduser()
        self.saved_map = SavedMap(map_file)

        # Where odometry started on the map: x [m], y [m], heading [degrees].
        # All zeros is right when the robot starts where it started for the map.
        x_m, y_m, degrees = self.declare_parameter(
            "start_correction", [0.0, 0.0, 0.0]
        ).value
        self.start = (x_m, y_m, math.radians(degrees))
        self.lost = self.declare_parameter("lost", False).value
        self.tracker = self.make_tracker()
        self.was_lost = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)

        # Transient Local gives the map to displays that join late.
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_publisher = self.create_publisher(OccupancyGrid, "/map", map_qos)
        self.publish_map()
        self.particle_publisher = self.create_publisher(PoseArray, "/particles", 10)
        self.lost_publisher = self.create_publisher(Bool, "/robot_lost", 10)

        self.scan = None
        self.next_report_s = 0.0
        self.create_subscription(LaserScan, "/scan", self.on_scan, 10)
        self.create_timer(0.05, self.use_scan)
        self.get_logger().info(f"Loaded {map_file}; waiting for scans.")

    def make_tracker(self) -> FindAndFollow:
        return FindAndFollow(self.saved_map, self.start, self.lost)

    def publish_map(self) -> None:
        message = OccupancyGrid()
        message.header.frame_id = "map"
        message.info.resolution = self.saved_map.resolution_m
        message.info.width = self.saved_map.width_cells
        message.info.height = self.saved_map.height_cells
        message.info.origin.position.x = self.saved_map.origin_x_m
        message.info.origin.position.y = self.saved_map.origin_y_m
        message.info.origin.orientation.w = 1.0
        message.data = self.saved_map.ros_data
        self.map_publisher.publish(message)

    def on_scan(self, scan: LaserScan) -> None:
        # Hold one scan at a time; scans that arrive while we search are skipped.
        if self.scan is None:
            self.scan = scan

    def use_scan(self) -> None:
        if self.scan is None:
            return
        scan = self.scan
        self.scan = None

        # Where did odometry place the LiDAR at the moment of this scan?
        stamp = Time.from_msg(scan.header.stamp)
        if not self.tf_buffer.can_transform("odom", scan.header.frame_id, stamp):
            return
        transform = self.tf_buffer.lookup_transform(
            "odom", scan.header.frame_id, stamp
        ).transform
        odometry = (
            transform.translation.x,
            transform.translation.y,
            2.0 * math.atan2(transform.rotation.z, transform.rotation.w),
        )

        points = scan_to_points(
            scan.ranges,
            scan.angle_min,
            scan.angle_increment,
            scan.range_min,
            scan.range_max,
        )
        pose, miss_m, accepted = self.tracker.update(points, odometry)
        if not rclpy.ok():  # Ctrl+C was pressed during the search
            return
        self.publish_place(scan)

        # Real time is fine here, because it only slows down the printing.
        if time.monotonic() >= self.next_report_s:
            self.next_report_s = time.monotonic() + REPORT_PERIOD_S
            self.report(odometry, pose, miss_m, accepted)

    def report(
        self,
        odometry: tuple[float, float, float],
        pose: tuple[float, float, float],
        miss_m: float,
        accepted: bool,
    ) -> None:
        if self.tracker.is_lost:
            particles = self.tracker.searcher.filter
            print(
                f"LOST, searching | {len(particles.particles)} guesses, spread "
                f"{particles.spread_m:4.2f} m",
                flush=True,
            )
            return
        note = "" if accepted else " | NO MATCH, using odometry only"
        print(
            f"Odometry {describe(odometry)} | On map {describe(pose)} | "
            f"miss={miss_m * 100:.1f} cm{note}",
            flush=True,
        )

    def publish_place(self, scan: LaserScan) -> None:
        # A lost robot sends no position, so nothing can drive by a wrong one. The path
        # follower hears that it is lost and turns it, so that it can look around.
        is_lost = self.tracker.is_lost
        self.lost_publisher.publish(Bool(data=is_lost))
        if is_lost:
            self.publish_particles(scan, self.tracker.searcher.filter.particles)
        else:
            self.publish_correction(scan)

        if is_lost != self.was_lost:
            if is_lost:
                print("LOST: searching the whole map. The robot must turn to look around.", flush=True)
            else:
                print("FOUND: following the robot again.", flush=True)
                self.publish_particles(scan, np.empty((0, 3)))  # clears them in RViz
        self.was_lost = is_lost

    def publish_particles(self, scan: LaserScan, particles: np.ndarray) -> None:
        step = max(1, math.ceil(len(particles) / SHOWN))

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
        self.particle_publisher.publish(message)

    def publish_correction(self, scan: LaserScan) -> None:
        x_m, y_m, heading = self.tracker.correction
        message = TransformStamped()
        message.header.stamp = scan.header.stamp
        message.header.frame_id = "map"
        message.child_frame_id = "odom"
        message.transform.translation.x = x_m
        message.transform.translation.y = y_m
        message.transform.rotation.z = math.sin(heading / 2.0)
        message.transform.rotation.w = math.cos(heading / 2.0)
        self.tf_broadcaster.sendTransform(message)


def main() -> None:
    rclpy.init()
    localizer = None
    try:
        localizer = Localizer()
        rclpy.spin(localizer)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if localizer is not None:
            localizer.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
