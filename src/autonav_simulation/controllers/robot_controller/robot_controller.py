# Main program of the robot, started by demo.launch.py.
# Each simulation step: read the sensors, choose a safe speed, drive the wheels,
# then publish the measurements and the wheel odometry to ROS.
# After reloading the world, press Real-time in Webots before starting this program.

import math

import rclpy

from differential_drive import WHEEL_RADIUS_M, WHEEL_SEPARATION_M, to_wheel_speeds
from lidar_scan import nearest_ahead_m
from motion_guard import ForwardObstacleGuard
from odometry import WheelOdometry
from pioneer_hardware import PioneerHardware
from robot_node import RobotNode
from sonar import SonarMedianFilter
from velocity_command import VelocityCommand

# Every third 32 ms step gives about 10 scans per simulated second.
SCAN_PUBLISH_STEPS = 3

REPORT_PERIOD_S = 1.0

# The LiDAR checks a strip this far to each side of straight ahead. It is narrower
# than the robot, so shelves beside a planned path do not cause false stops.
HALF_WIDTH_M = 0.12

# The sonar sits this far in front of the LiDAR, so both measure from one place.
SONAR_AHEAD_OF_LIDAR_M = 0.164


class RobotController:
    def __init__(self, hardware: PioneerHardware, node: RobotNode) -> None:
        self.hardware = hardware
        self.node = node

        self.command = VelocityCommand()
        node.listen_for_commands(self.command.receive)

        self.guard = ForwardObstacleGuard(stop_distance_m=node.stop_distance_m)
        self.last_guard_reason = None

        # Five samples at 32 ms reject single outliers but add about 64 ms of delay.
        self.sonar_filter = SonarMedianFilter(window_size=5)

        # Unknown until the first scan arrives.
        self.lidar_ahead_m = float("nan")

        self.odometry = WheelOdometry(WHEEL_RADIUS_M, WHEEL_SEPARATION_M)
        self.last_odometry_time_s = None

        self.step_count = 0
        self.next_report_s = hardware.time_s + REPORT_PERIOD_S

    def run(self) -> None:
        self.hardware.start_motors()

        while rclpy.ok() and self.hardware.step():
            # Handle a waiting ROS message without delaying the next Webots step.
            rclpy.spin_once(self.node, timeout_sec=0.0)
            self.step_count += 1

            sonar_m = self.hardware.read_sonar_m()
            filtered_sonar_m = self.sonar_filter.update(sonar_m)

            self.drive(self.obstacle_distance_m(filtered_sonar_m))
            self.publish_sensors(sonar_m, filtered_sonar_m)
            self.update_odometry()

    def obstacle_distance_m(self, filtered_sonar_m: float) -> float:
        # A slanted wall sends no sonar echo back, but the LiDAR still sees it.
        if math.isnan(filtered_sonar_m):
            return filtered_sonar_m
        return min(filtered_sonar_m, self.lidar_ahead_m)

    def drive(self, obstacle_m: float) -> None:
        # The guard has the last word before a speed reaches the wheels.
        v, w = self.command.current()
        v, w, reason = self.guard.apply(v, w, obstacle_m)

        # Log changes only, rather than the same message every step.
        if reason != self.last_guard_reason:
            self.node.get_logger().info(f"Motion guard: {reason}")
            self.last_guard_reason = reason

        self.hardware.set_wheel_speeds(*to_wheel_speeds(v, w))

    def publish_sensors(self, sonar_m: float, filtered_sonar_m: float) -> None:
        now_s = self.hardware.time_s
        self.node.publish_robot_name(self.hardware.name)
        self.node.publish_clock(now_s)
        self.node.publish_sonar(now_s, sonar_m, filtered_sonar_m)

        if self.hardware.has_gyro:
            self.node.publish_gyro(now_s, self.hardware.read_gyro())

        if self.hardware.has_ground_truth:
            self.node.publish_ground_truth(now_s, self.hardware.read_ground_truth())

        if self.hardware.has_lidar and self.step_count % SCAN_PUBLISH_STEPS == 0:
            period_s = SCAN_PUBLISH_STEPS * self.hardware.time_step_ms / 1000.0
            scan = self.hardware.read_scan()
            self.node.publish_scan(now_s, scan, period_s)
            ahead_m = nearest_ahead_m(scan, HALF_WIDTH_M)
            self.lidar_ahead_m = ahead_m - SONAR_AHEAD_OF_LIDAR_M

    def update_odometry(self) -> None:
        now_s = self.hardware.time_s
        left_rad, right_rad = self.hardware.read_wheel_angles()

        # Skip a bad sample and keep the last good one as the starting point.
        if not (math.isfinite(left_rad) and math.isfinite(right_rad)):
            return

        # After a world reset the old wheel angles mean nothing; start a fresh run.
        previous_s = self.last_odometry_time_s
        if previous_s is not None and now_s <= previous_s:
            raise RuntimeError("Simulation time reset: restart the controller.")

        wheel_step = self.odometry.update(left_rad, right_rad)
        self.last_odometry_time_s = now_s

        # The first reading only sets the starting point.
        if wheel_step is None or previous_s is None:
            return

        forward_m, turn_rad = wheel_step
        elapsed_s = now_s - previous_s
        v = forward_m / elapsed_s
        w = turn_rad / elapsed_s

        self.node.publish_odometry(now_s, self.odometry, v, w)
        self.report(now_s, v, w)

    def report(self, now_s: float, v: float, w: float) -> None:
        # Only the terminal output is slowed down; ROS gets every step.
        if now_s < self.next_report_s:
            return

        self.next_report_s = now_s + REPORT_PERIOD_S
        print(
            f"x={self.odometry.x_m:.3f} m | "
            f"y={self.odometry.y_m:.3f} m | "
            f"Heading={math.degrees(self.odometry.yaw_rad):.1f} deg | "
            f"v={v:.3f} m/s | "
            f"w={w:.3f} rad/s",
            flush=True,
        )


def main() -> None:
    hardware = PioneerHardware()
    hardware.print_details()

    rclpy.init()
    node = RobotNode(has_lidar=hardware.has_lidar)

    try:
        RobotController(hardware, node).run()
    except KeyboardInterrupt:
        pass
    finally:
        # Always stop the wheels, also after an error.
        hardware.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
