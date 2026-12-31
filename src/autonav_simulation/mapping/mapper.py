#!/usr/bin/env python3
# Listens to /scan and TF, and publishes the growing map on /map once per second.
# The /autonav/save_map service writes the current map to a file.
# It never commands the robot, so it can be stopped and restarted at any time.
# The map trusts the odom -> base_link pose completely; any drift will bend the map.
# slam_mapper.py builds on this class and corrects the drift.

import math
from collections import deque
from pathlib import Path

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from map_file import save_map
from occupancy_grid import OccupancyGridMap

# 10 x 10 m of 5 cm cells, placed to cover the warehouse from the start position.
RESOLUTION_M = 0.05
SIZE_CELLS = 200
ORIGIN_X_M = -2.5
ORIGIN_Y_M = -5.0


def latest_only() -> QoSProfile:
    # Transient Local gives the latest message to displays that join late.
    return QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Mapper(Node):
    # The fixed frame the map is drawn in.
    map_frame = "odom"

    def __init__(self, name: str = "autonav_mapper") -> None:
        super().__init__(name)

        self.grid = self.make_grid()
        self.scans_added = 0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Scans wait here until the robot pose for the same moment has arrived.
        self.waiting_scans = deque(maxlen=20)
        self.create_subscription(LaserScan, "/scan", self.on_scan, 10)

        self.map_publisher = self.create_publisher(OccupancyGrid, "/map", latest_only())

        # File name without an ending; saving again replaces the older map.
        default_path = Path.home() / "autonav_ws" / "maps" / "warehouse"
        self.map_path = Path(
            self.declare_parameter("map_path", str(default_path)).value
        ).expanduser()
        self.create_service(Trigger, "/autonav/save_map", self.on_save_map)

        self.create_timer(0.1, self.add_waiting_scans)
        self.create_timer(1.0, self.publish_map)
        self.get_logger().info("Mapper started; waiting for scans.")

    def make_grid(self) -> OccupancyGridMap:
        return OccupancyGridMap(
            SIZE_CELLS, SIZE_CELLS, RESOLUTION_M, ORIGIN_X_M, ORIGIN_Y_M
        )

    def on_scan(self, scan: LaserScan) -> None:
        self.waiting_scans.append(scan)

    def add_waiting_scans(self) -> None:
        while self.waiting_scans:
            scan = self.waiting_scans[0]
            stamp = Time.from_msg(scan.header.stamp)
            frame = scan.header.frame_id

            if not self.tf_buffer.can_transform("odom", frame, stamp):
                return

            self.waiting_scans.popleft()
            pose = self.tf_buffer.lookup_transform("odom", frame, stamp).transform

            # The robot stays level, so its rotation is heading only.
            yaw = 2.0 * math.atan2(pose.rotation.z, pose.rotation.w)

            self.use_scan((pose.translation.x, pose.translation.y, yaw), scan)

    def use_scan(self, pose: tuple[float, float, float], scan: LaserScan) -> None:
        # The pose is where odometry placed the LiDAR at the moment of this scan.
        self.grid.add_scan(
            *pose,
            scan.ranges,
            scan.angle_min,
            scan.angle_increment,
            scan.range_min,
            scan.range_max,
        )

        self.scans_added += 1
        if self.scans_added == 1:
            self.get_logger().info("First scan added to the map.")

    def publish_map(self) -> None:
        if self.scans_added == 0:
            return
        self.map_publisher.publish(self.to_message(self.grid))

    def to_message(self, grid: OccupancyGridMap) -> OccupancyGrid:
        message = OccupancyGrid()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.map_frame
        message.info.resolution = RESOLUTION_M
        message.info.width = SIZE_CELLS
        message.info.height = SIZE_CELLS
        message.info.origin.position.x = ORIGIN_X_M
        message.info.origin.position.y = ORIGIN_Y_M
        message.info.origin.orientation.w = 1.0
        message.data = grid.to_ros_data()
        return message

    def on_save_map(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        if self.scans_added == 0:
            response.success = False
            response.message = "There is no map yet; no scan has been added."
            return response

        try:
            save_map(
                self.map_path,
                self.grid.to_ros_data(),
                SIZE_CELLS,
                SIZE_CELLS,
                RESOLUTION_M,
                ORIGIN_X_M,
                ORIGIN_Y_M,
            )
        except OSError as error:
            response.success = False
            response.message = f"Could not save the map: {error}"
        else:
            response.success = True
            response.message = f"Saved {self.map_path}.pgm and .yaml"

        self.get_logger().info(response.message)
        return response


def main() -> None:
    rclpy.init()
    mapper = Mapper()
    try:
        rclpy.spin(mapper)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        mapper.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
