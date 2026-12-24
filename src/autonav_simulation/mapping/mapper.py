#!/usr/bin/env python3
# Listens to /scan and TF, and publishes the growing map on /map once per second.
# It never commands the robot, so it can be stopped and restarted at any time.
# The map trusts wheel odometry completely; any odometry drift will bend the map.

import math
from collections import deque

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from occupancy_grid import OccupancyGridMap

# The fixed frame the map is drawn in.
MAP_FRAME = "odom"

# 10 x 10 m of 5 cm cells, placed to cover the warehouse from the start position.
RESOLUTION_M = 0.05
SIZE_CELLS = 200
ORIGIN_X_M = -2.5
ORIGIN_Y_M = -5.0


class Mapper(Node):
    def __init__(self) -> None:
        super().__init__("autonav_mapper")

        self.grid = OccupancyGridMap(
            SIZE_CELLS, SIZE_CELLS, RESOLUTION_M, ORIGIN_X_M, ORIGIN_Y_M
        )
        self.scans_added = 0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Scans wait here until the robot pose for the same moment has arrived.
        self.waiting_scans = deque(maxlen=20)
        self.create_subscription(LaserScan, "/scan", self.on_scan, 10)

        # Transient Local gives the latest map to displays that join late.
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_publisher = self.create_publisher(OccupancyGrid, "/map", map_qos)

        self.create_timer(0.1, self.add_waiting_scans)
        self.create_timer(1.0, self.publish_map)
        self.get_logger().info("Mapper started; waiting for scans.")

    def on_scan(self, scan: LaserScan) -> None:
        self.waiting_scans.append(scan)

    def add_waiting_scans(self) -> None:
        while self.waiting_scans:
            scan = self.waiting_scans[0]
            stamp = Time.from_msg(scan.header.stamp)
            frame = scan.header.frame_id

            if not self.tf_buffer.can_transform(MAP_FRAME, frame, stamp):
                return

            self.waiting_scans.popleft()
            pose = self.tf_buffer.lookup_transform(MAP_FRAME, frame, stamp).transform

            # The robot stays level, so its rotation is heading only.
            yaw = 2.0 * math.atan2(pose.rotation.z, pose.rotation.w)

            self.grid.add_scan(
                pose.translation.x,
                pose.translation.y,
                yaw,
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

        message = OccupancyGrid()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = MAP_FRAME
        message.info.resolution = RESOLUTION_M
        message.info.width = SIZE_CELLS
        message.info.height = SIZE_CELLS
        message.info.origin.position.x = ORIGIN_X_M
        message.info.origin.position.y = ORIGIN_Y_M
        message.info.origin.orientation.w = 1.0
        message.data = self.grid.to_ros_data()
        self.map_publisher.publish(message)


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
