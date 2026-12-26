#!/usr/bin/env python3
# Runs one delivery: pickup station, delivery station, then home.
# It sends one goal at a time and waits for the path follower's answer on
# /drive_result. It never moves the robot itself.

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from delivery_mission import DeliveryMission, State, Stop
from path_follower import GOAL_REACHED

# Places on the map [m], and how long to stand there for loading [s].
STOPS = [
    Stop("pickup station", 0.0, 1.75, wait_s=3.0),
    Stop("delivery station", 4.0, -1.75, wait_s=3.0),
    Stop("home", 0.0, 0.0, wait_s=0.0),
]

# Give up if one drive takes longer than this; the longest needs about 45 s.
DRIVE_TIMEOUT_S = 90.0


class MissionRunner(Node):
    def __init__(self) -> None:
        super().__init__("autonav_mission")
        self.mission = DeliveryMission(STOPS)
        self.drive_started_s = None

        self.goal_publisher = self.create_publisher(PoseStamped, "/goal_pose", 10)
        self.create_subscription(String, "/drive_result", self.on_result, 10)
        self.create_timer(0.2, self.update)

    @property
    def finished(self) -> bool:
        return self.mission.state in (State.DONE, State.FAILED)

    def now_s(self) -> float:
        # Simulation time, so a paused Webots also pauses the mission.
        return self.get_clock().now().nanoseconds / 1e9

    def update(self) -> None:
        if self.finished:
            return

        if self.drive_started_s is None:
            if self.is_connected():
                self.start_drive()
            return

        if self.mission.leave_if_ready(self.now_s()):
            self.start_drive()
        elif self.mission.state is State.DONE:
            self.get_logger().info("Mission complete.")
        elif self.mission.state is State.DRIVING:
            if self.now_s() - self.drive_started_s > DRIVE_TIMEOUT_S:
                self.give_up("the drive took too long.")

    def is_connected(self) -> bool:
        # A goal sent before the planner, follower and clock are found is lost.
        return (
            self.goal_publisher.get_subscription_count() > 0
            and self.count_publishers("/drive_result") > 0
            and self.now_s() > 0.0
        )

    def start_drive(self) -> None:
        stop = self.mission.stop
        self.get_logger().info(f"Driving to: {stop.name}")

        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.pose.position.x = stop.x_m
        goal.pose.position.y = stop.y_m
        goal.pose.orientation.w = 1.0
        self.goal_publisher.publish(goal)
        self.drive_started_s = self.now_s()

    def on_result(self, result: String) -> None:
        # Ignore answers that belong to somebody else's drive.
        if self.drive_started_s is None or self.mission.state is not State.DRIVING:
            return

        if result.data != GOAL_REACHED:
            self.give_up(result.data)
            return

        stop = self.mission.stop
        self.mission.arrive(self.now_s())
        self.get_logger().info(f"Arrived: {stop.name}")
        if stop.wait_s > 0.0:
            self.get_logger().info(f"Waiting {stop.wait_s:.0f} s.")

    def give_up(self, reason: str) -> None:
        self.mission.fail()
        self.get_logger().error(
            f"Mission failed on the way to {self.mission.stop.name}: {reason}"
        )


def main() -> None:
    rclpy.init()
    runner = MissionRunner()
    try:
        while not runner.finished:
            rclpy.spin_once(runner)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        runner.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
