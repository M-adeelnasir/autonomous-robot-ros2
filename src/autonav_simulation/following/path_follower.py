#!/usr/bin/env python3
# Drives the robot along each new path on /plan by sending speeds on /cmd_vel.
# It needs the localizer, and it stops the robot when the robot's place is unknown.
# The sonar guard in the robot controller still has the last word.

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from pure_pursuit import PurePursuit

# Stop if the localizer sends no newer position for this long.
POSITION_TIMEOUT_S = 1.0


class PathFollower(Node):
    def __init__(self) -> None:
        super().__init__("autonav_path_follower")
        self.pursuit = None
        self.last_stamp = None
        self.last_new_position_s = 0.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.speed_publisher = self.create_publisher(Twist, "/cmd_vel", 1)

        # Only paths sent from now on count, so starting this program never
        # makes the robot drive an old path.
        self.create_subscription(Path, "/plan", self.on_path, 10)

        # The robot stops by itself after 0.5 s without a new speed.
        self.create_timer(0.1, self.drive)
        self.get_logger().info("Ready. The robot will drive when you send a goal.")

    def on_path(self, path: Path) -> None:
        points = [(pose.pose.position.x, pose.pose.position.y) for pose in path.poses]
        if not points:
            self.stop("The planner found no path.")
            return

        self.pursuit = PurePursuit(points)
        self.last_new_position_s = time.monotonic()
        self.get_logger().info("New path: driving.")

    def drive(self) -> None:
        if self.pursuit is None:
            return

        try:
            robot = self.tf_buffer.lookup_transform("map", "base_link", Time())
        except TransformException:
            self.stop("The robot's place is unknown. Is the localizer running?")
            return

        # TF keeps repeating the last position, so check that it is still new.
        stamp = Time.from_msg(robot.header.stamp)
        if stamp != self.last_stamp:
            self.last_stamp = stamp
            self.last_new_position_s = time.monotonic()
        elif time.monotonic() - self.last_new_position_s > POSITION_TIMEOUT_S:
            self.stop("No new position from the localizer.")
            return

        position = robot.transform.translation
        rotation = robot.transform.rotation
        heading = 2.0 * math.atan2(rotation.z, rotation.w)

        speed, turn = self.pursuit.command(position.x, position.y, heading)
        if speed == 0.0 and turn == 0.0:
            self.stop("Goal reached.")
            return
        self.send(speed, turn)

    def send(self, speed: float, turn: float) -> None:
        message = Twist()
        message.linear.x = speed
        message.angular.z = turn
        self.speed_publisher.publish(message)

    def stop(self, reason: str) -> None:
        # Forget the path, so the robot waits for a new goal.
        self.pursuit = None
        self.send(0.0, 0.0)
        self.get_logger().info(f"Stopped: {reason}")


def main() -> None:
    rclpy.init()
    follower = PathFollower()
    try:
        rclpy.spin(follower)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Without new speeds, the robot's own timeout stops it within 0.5 s.
        follower.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
