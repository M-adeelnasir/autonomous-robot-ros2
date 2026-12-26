#!/usr/bin/env python3
# Waits for a goal on /goal_pose and publishes a safe path to it on /plan.
# While the robot drives, it watches the LiDAR for obstacles that are not on the
# saved map, and plans again when one of them blocks the path.
# It needs the localizer. It only draws paths; it never moves the robot.

import math
from collections import deque

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from grid_planner import Cell, find_path, find_safe_cells
from live_map import LiveMap, grow

# The robot reaches about 0.32 m from its centre; the rest is spare room.
SAFETY_GAP_M = 0.40

# Plan again when an obstacle is this close to the path. It is a little less than
# the safety gap, so small measuring errors do not cause new paths all the time.
BLOCKED_GAP_M = 0.35

# If the robot stands too close to something, start from a safe cell this near.
START_SEARCH_M = 0.40


class PathPlanner(Node):
    def __init__(self) -> None:
        super().__init__("autonav_path_planner")
        self.map_info = None
        self.live_map = None
        self.obstacles = set()

        # The goal the robot is driving to, and the path it follows.
        self.goal = None
        self.path = []

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Transient Local hands over the last message, even if it was sent earlier.
        latest = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_publisher = self.create_publisher(Path, "/plan", latest)
        self.obstacle_publisher = self.create_publisher(
            OccupancyGrid, "/new_obstacles", latest
        )
        self.create_subscription(OccupancyGrid, "/map", self.on_map, latest)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal, 10)
        self.create_subscription(String, "/drive_result", self.on_drive_result, 10)

        # Scans wait here until the robot's place at the same moment is known.
        self.waiting_scans = deque(maxlen=20)
        self.create_subscription(LaserScan, "/scan", self.on_scan, 10)

        self.create_timer(0.1, self.add_waiting_scans)
        self.create_timer(0.5, self.check_path)
        self.get_logger().info("Waiting for the map. Is the localizer running?")

    def on_map(self, message: OccupancyGrid) -> None:
        self.map_info = message.info
        self.live_map = LiveMap(
            message.data,
            message.info.width,
            message.info.height,
            message.info.resolution,
            message.info.origin.position.x,
            message.info.origin.position.y,
        )
        self.get_logger().info("Map received. Send a goal.")

    def on_scan(self, scan: LaserScan) -> None:
        self.waiting_scans.append(scan)

    def add_waiting_scans(self) -> None:
        while self.live_map is not None and self.waiting_scans:
            scan = self.waiting_scans[0]
            stamp = Time.from_msg(scan.header.stamp)
            frame = scan.header.frame_id
            if not self.tf_buffer.can_transform("map", frame, stamp):
                return

            self.waiting_scans.popleft()
            lidar = self.tf_buffer.lookup_transform("map", frame, stamp).transform
            self.live_map.grid.add_scan(
                lidar.translation.x,
                lidar.translation.y,
                2.0 * math.atan2(lidar.rotation.z, lidar.rotation.w),
                scan.ranges,
                scan.angle_min,
                scan.angle_increment,
                scan.range_min,
                scan.range_max,
            )

    def check_path(self) -> None:
        if self.live_map is None:
            return

        obstacles = self.live_map.find_obstacles()
        if obstacles != self.obstacles:
            self.obstacles = obstacles
            self.publish_obstacles()

        robot = self.find_robot()
        if self.goal is None or not self.path or robot is None:
            return

        # Only the part that is still ahead of the robot matters.
        nearest = min(
            range(len(self.path)), key=lambda i: math.dist(self.path[i], robot)
        )
        ahead = set(self.path[nearest:])
        gap_cells = BLOCKED_GAP_M / self.map_info.resolution
        if not grow(ahead, gap_cells).isdisjoint(self.obstacles):
            self.get_logger().info("Something blocks the path. Planning a new one.")
            self.plan(robot)

    def on_goal(self, goal: PoseStamped) -> None:
        if self.live_map is None:
            self.get_logger().warning("No map yet.")
            return
        if goal.header.frame_id != "map":
            self.get_logger().warning("Set Fixed Frame to map in RViz, then try again.")
            return

        robot = self.find_robot()
        if robot is None:
            self.get_logger().warning("The robot's place is unknown.")
            return

        self.goal = self.to_cell(goal.pose.position.x, goal.pose.position.y)
        self.plan(robot)

    def on_drive_result(self, _: String) -> None:
        # The drive has ended, so there is no path to watch any more.
        self.goal = None
        self.path = []

    def find_robot(self) -> Cell | None:
        try:
            robot = self.tf_buffer.lookup_transform("map", "base_link", Time())
        except TransformException:
            return None
        return self.to_cell(
            robot.transform.translation.x, robot.transform.translation.y
        )

    def plan(self, robot: Cell) -> None:
        safe = find_safe_cells(
            self.live_map.combine(self.obstacles),
            self.map_info.width,
            self.map_info.height,
            SAFETY_GAP_M / self.map_info.resolution,
        )
        start = self.nearest_safe_cell(safe, robot)

        if start is None:
            self.get_logger().warning("The robot is too close to a wall to plan.")
        elif self.goal not in safe:
            self.get_logger().warning(
                "The goal is too close to a wall or obstacle, or on unknown floor."
            )

        # An empty path also clears the old one in RViz and stops the robot.
        self.path = [] if start is None else find_path(safe, start, self.goal)
        self.publish_path()
        if self.path:
            length_m = self.map_info.resolution * sum(
                math.dist(first, second)
                for first, second in zip(self.path, self.path[1:])
            )
            self.get_logger().info(
                f"Path found: {length_m:.2f} m, {len(self.path)} cells."
            )
        else:
            self.goal = None
            self.get_logger().warning("No safe path to this goal.")

    def nearest_safe_cell(self, safe: set[Cell], robot: Cell) -> Cell | None:
        if robot in safe:
            return robot
        nearby = grow({robot}, START_SEARCH_M / self.map_info.resolution) & safe
        return min(nearby, key=lambda cell: math.dist(cell, robot), default=None)

    def to_cell(self, x_m: float, y_m: float) -> Cell:
        origin = self.map_info.origin.position
        return (
            math.floor((x_m - origin.x) / self.map_info.resolution),
            math.floor((y_m - origin.y) / self.map_info.resolution),
        )

    def publish_path(self) -> None:
        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = self.get_clock().now().to_msg()

        origin = self.map_info.origin.position
        for column, row in self.path:
            # Adding half a cell puts each point in the middle of its cell.
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = origin.x + (column + 0.5) * self.map_info.resolution
            pose.pose.position.y = origin.y + (row + 0.5) * self.map_info.resolution
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.path_publisher.publish(path)

    def publish_obstacles(self) -> None:
        # Only for RViz: 100 where something new stands, 0 everywhere else.
        message = OccupancyGrid()
        message.header.frame_id = "map"
        message.info = self.map_info
        data = [0] * (self.map_info.width * self.map_info.height)
        for column, row in self.obstacles:
            data[row * self.map_info.width + column] = 100
        message.data = data
        self.obstacle_publisher.publish(message)


def main() -> None:
    rclpy.init()
    planner = PathPlanner()
    try:
        rclpy.spin(planner)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        planner.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
