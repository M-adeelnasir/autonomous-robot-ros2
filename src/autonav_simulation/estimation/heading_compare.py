#!/usr/bin/env python3
# Prints the heading from the wheels beside the heading from the gyro.
# It only listens, so it cannot move the robot or change its pose estimate.
# Keep the robot still for the first few seconds while the gyro bias is measured.

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu

from gyro_heading import GyroHeading

# Below these wheel-odometry speeds the robot counts as still.
STILL_SPEED_M_S = 0.001
STILL_TURN_RAD_S = 0.001

REPORT_PERIOD_S = 1.0


def wrap_angle(angle_rad: float) -> float:
    # Bring an angle into the range -pi to pi.
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


class HeadingCompare(Node):
    def __init__(self) -> None:
        super().__init__("autonav_heading_compare")
        self.start_over()

        self.create_subscription(Imu, "/imu/data", self.on_imu, 50)
        self.create_subscription(Odometry, "/odom", self.on_odom, 50)

    def start_over(self) -> None:
        self.gyro = GyroHeading()
        self.is_still = False
        self.last_imu_time_s = None
        self.last_wheel_yaw_rad = None
        self.wheel_heading_rad = 0.0
        self.next_report_s = None
        self.get_logger().info("Measuring the gyro bias; keep the robot still.")

    def on_odom(self, message: Odometry) -> None:
        twist = message.twist.twist
        self.is_still = (
            abs(twist.linear.x) < STILL_SPEED_M_S
            and abs(twist.angular.z) < STILL_TURN_RAD_S
        )

        rotation = message.pose.pose.orientation
        yaw = 2.0 * math.atan2(rotation.z, rotation.w)

        # Both headings start from 0 when the gyro calibration ends.
        if self.last_wheel_yaw_rad is not None and self.gyro.is_calibrated:
            self.wheel_heading_rad += wrap_angle(yaw - self.last_wheel_yaw_rad)
        self.last_wheel_yaw_rad = yaw

    def on_imu(self, message: Imu) -> None:
        now_s = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9

        if self.last_imu_time_s is None:
            self.last_imu_time_s = now_s
            return

        elapsed_s = now_s - self.last_imu_time_s
        if elapsed_s <= 0.0:
            # Simulation time went back, so the controller or world was restarted.
            self.start_over()
            return
        self.last_imu_time_s = now_s

        was_calibrated = self.gyro.is_calibrated
        self.gyro.update(message.angular_velocity.z, elapsed_s, self.is_still)

        if not self.gyro.is_calibrated:
            return
        if not was_calibrated:
            self.next_report_s = now_s
            self.get_logger().info(
                f"Gyro bias: {self.gyro.bias_rad_s:.4f} rad/s. You can drive now."
            )

        if now_s >= self.next_report_s:
            self.next_report_s = now_s + REPORT_PERIOD_S
            self.report()

    def report(self) -> None:
        wheels = math.degrees(self.wheel_heading_rad)
        raw = math.degrees(self.gyro.raw_heading_rad)
        corrected = math.degrees(self.gyro.corrected_heading_rad)
        self.get_logger().info(
            f"wheels {wheels:7.2f} deg | "
            f"gyro raw {raw:7.2f} deg | "
            f"gyro corrected {corrected:7.2f} deg"
        )


def main() -> None:
    rclpy.init()
    node = HeadingCompare()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
