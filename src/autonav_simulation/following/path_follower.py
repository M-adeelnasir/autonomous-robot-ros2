#!/usr/bin/env python3
# Drives the robot along each new path on /plan by sending speeds on /cmd_vel.
# It needs the localizer, and it stops the robot when the robot's place is unknown.
# When the localizer says that the robot is lost, it turns on the spot to look around.
# The guard in the robot controller still has the last word.

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from pure_pursuit import PurePursuit

# Stop if the localizer sends no newer position for this long.
POSITION_TIMEOUT_S = 1.0

# Stop if the robot is told to drive but stays in one place for this long.
STUCK_TIMEOUT_S = 5.0
MOVED_M = 0.05
MOVED_RAD = 0.1

# The localizer needs longer for a scan while it searches the whole map.
LOST_TIMEOUT_S = 3.0

# A lost robot turns at this speed, for at most this long (about two and a half turns).
LOOK_AROUND_RAD_S = 0.4
LOOK_AROUND_S = 40.0

# Sent on /drive_result at the goal; any other text says why the drive stopped.
GOAL_REACHED = "Goal reached."


class PathFollower(Node):
    def __init__(self) -> None:
        super().__init__("autonav_path_follower")
        self.pursuit = None
        self.last_stamp = None
        self.last_new_position_s = 0.0
        self.last_place = None
        self.last_moved_s = 0.0
        self.is_lost = False
        self.last_lost_s = 0.0
        self.look_until_s = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.speed_publisher = self.create_publisher(Twist, "/cmd_vel", 1)
        self.result_publisher = self.create_publisher(String, "/drive_result", 10)

        # Only paths sent from now on count, so starting this program never
        # makes the robot drive an old path.
        self.create_subscription(Path, "/plan", self.on_path, 10)
        self.create_subscription(Bool, "/robot_lost", self.on_lost, 10)

        # The robot stops by itself after 0.5 s without a new speed.
        self.create_timer(0.1, self.drive)
        self.get_logger().info("Ready. The robot will drive when you send a goal.")

    def on_path(self, path: Path) -> None:
        points = [(pose.pose.position.x, pose.pose.position.y) for pose in path.poses]
        if not points:
            self.stop("The planner found no path.")
            return

        self.pursuit = PurePursuit(points)
        self.last_place = None
        self.last_new_position_s = time.monotonic()
        self.get_logger().info("New path: driving.")

    def on_lost(self, message: Bool) -> None:
        self.is_lost = message.data
        self.last_lost_s = time.monotonic()

    def look_around(self) -> bool:
        # True while the robot is lost. An old message does not count, because then
        # the localizer has stopped and turning would not help.
        now_s = time.monotonic()
        if not self.is_lost or now_s - self.last_lost_s > LOST_TIMEOUT_S:
            if self.look_until_s is not None:
                self.look_until_s = None
                self.send(0.0, 0.0)
                if not self.is_lost:
                    self.get_logger().info("The robot knows its place. Send a goal.")
            return False

        if self.look_until_s is None:
            self.look_until_s = now_s + LOOK_AROUND_S
            if self.pursuit is not None:
                self.stop("The robot is lost.")
            self.get_logger().info("The robot is lost: turning to look around.")
        if now_s < self.look_until_s:
            self.send(0.0, LOOK_AROUND_RAD_S)
        return True

    def drive(self) -> None:
        if self.look_around():
            return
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
            self.stop(GOAL_REACHED)
            return
        if self.is_stuck(position.x, position.y, heading):
            self.stop("The robot is not moving. See its Motion guard message.")
            return
        self.send(speed, turn)

    def is_stuck(self, x_m: float, y_m: float, heading: float) -> bool:
        now_s = time.monotonic()
        if (
            self.last_place is None
            or math.dist((x_m, y_m), self.last_place[:2]) > MOVED_M
            or abs(heading - self.last_place[2]) > MOVED_RAD
        ):
            self.last_place = (x_m, y_m, heading)
            self.last_moved_s = now_s
        return now_s - self.last_moved_s > STUCK_TIMEOUT_S

    def send(self, speed: float, turn: float) -> None:
        message = Twist()
        message.linear.x = speed
        message.angular.z = turn
        self.speed_publisher.publish(message)

    def stop(self, reason: str) -> None:
        # Forget the path, so the robot waits for a new goal.
        self.pursuit = None
        self.send(0.0, 0.0)
        self.result_publisher.publish(String(data=reason))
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
