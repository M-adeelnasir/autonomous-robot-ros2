#!/usr/bin/env python3
# Waits for a goal on /goal_pose and publishes a safe path to it on /plan.
# It needs the localizer, for the saved map and the robot's place on it.
# It only draws the path; it never moves the robot.

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from grid_planner import Cell, find_path, find_safe_cells

# The robot reaches about 0.25 m from its centre; the rest is spare room.
SAFETY_GAP_M = 0.35


class PathPlanner(Node):
    def __init__(self) -> None:
        super().__init__("autonav_path_planner")
        self.map_info = None
        self.safe = set()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Transient Local hands over the last message, even if it was sent earlier.
        latest = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_publisher = self.create_publisher(Path, "/plan", latest)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, latest)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal, 10)
        self.get_logger().info("Waiting for the map. Is the localizer running?")

    def on_map(self, message: OccupancyGrid) -> None:
        self.map_info = message.info
        self.safe = find_safe_cells(
            message.data,
            message.info.width,
            message.info.height,
            SAFETY_GAP_M / message.info.resolution,
        )
        self.get_logger().info(
            f"Map received: {len(self.safe)} safe cells. Send a goal."
        )

    def on_goal(self, goal: PoseStamped) -> None:
        if self.map_info is None:
            self.get_logger().warning("No map yet.")
            return
        if goal.header.frame_id != "map":
            self.get_logger().warning("Set Fixed Frame to map in RViz, then try again.")
            return

        try:
            robot = self.tf_buffer.lookup_transform("map", "base_link", Time())
        except TransformException as error:
            self.get_logger().warning(f"The robot's place is unknown: {error}")
            return

        start = self.to_cell(
            robot.transform.translation.x, robot.transform.translation.y
        )
        end = self.to_cell(goal.pose.position.x, goal.pose.position.y)

        if start not in self.safe:
            self.get_logger().warning("The robot is too close to a wall to plan.")
        elif end not in self.safe:
            self.get_logger().warning(
                "The goal is in a wall, too close to one, or on unknown floor."
            )

        # An empty path also clears the old one in RViz.
        cells = find_path(self.safe, start, end)
        self.publish_path(cells)
        if cells:
            length_m = self.map_info.resolution * sum(
                math.dist(first, second) for first, second in zip(cells, cells[1:])
            )
            self.get_logger().info(f"Path found: {length_m:.2f} m, {len(cells)} cells.")
        else:
            self.get_logger().warning("No safe path to this goal.")

    def to_cell(self, x_m: float, y_m: float) -> Cell:
        origin = self.map_info.origin.position
        return (
            math.floor((x_m - origin.x) / self.map_info.resolution),
            math.floor((y_m - origin.y) / self.map_info.resolution),
        )

    def publish_path(self, cells: list[Cell]) -> None:
        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = self.get_clock().now().to_msg()

        origin = self.map_info.origin.position
        for column, row in cells:
            # Adding half a cell puts each point in the middle of its cell.
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = origin.x + (column + 0.5) * self.map_info.resolution
            pose.pose.position.y = origin.y + (row + 0.5) * self.map_info.resolution
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.path_publisher.publish(path)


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
