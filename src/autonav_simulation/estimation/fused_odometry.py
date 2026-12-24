#!/usr/bin/env python3
# Combines /odom (wheels) and /imu/data (gyro) into a better pose on /odom_fused.
# With publish_tf on, it also places the robot in TF, for RViz and the mapper.
# Keep the robot still for the first few seconds while the gyro bias is measured.

import math

import rclpy
from message_filters import Subscriber, TimeSynchronizer
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

from gyro_heading import GyroHeading
from heading_fusion import HeadingFusion

# Below these wheel-odometry speeds the robot counts as still.
STILL_SPEED_M_S = 0.001
STILL_TURN_RAD_S = 0.001

REPORT_PERIOD_S = 1.0


def wrap_angle(angle_rad: float) -> float:
    # Bring an angle into the range -pi to pi.
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


class FusedOdometry(Node):
    def __init__(self) -> None:
        super().__init__("autonav_fused_odometry")
        self.start_over()

        self.publisher = self.create_publisher(Odometry, "/odom_fused", 10)

        # Turn this on only when the controller does not publish the same transform.
        self.publish_tf = self.declare_parameter("publish_tf", False).value
        self.tf_broadcaster = TransformBroadcaster(self)

        # Calls on_pair only with two messages from the same moment.
        self.imu_subscriber = Subscriber(self, Imu, "/imu/data")
        self.odom_subscriber = Subscriber(self, Odometry, "/odom")
        self.pairs = TimeSynchronizer(
            [self.imu_subscriber, self.odom_subscriber], 50
        )
        self.pairs.registerCallback(self.on_pair)

    def start_over(self) -> None:
        self.gyro = GyroHeading()

        # The fused pose starts from the wheel pose once the gyro is calibrated.
        self.fusion = None
        self.x_m = 0.0
        self.y_m = 0.0

        self.last_time_s = None
        self.last_wheel_yaw_rad = 0.0
        self.next_report_s = 0.0
        self.slip_steps = 0
        self.get_logger().info("Measuring the gyro bias; keep the robot still.")

    def on_pair(self, imu: Imu, odom: Odometry) -> None:
        now_s = odom.header.stamp.sec + odom.header.stamp.nanosec * 1e-9
        rotation = odom.pose.pose.orientation
        wheel_yaw = 2.0 * math.atan2(rotation.z, rotation.w)

        if self.last_time_s is None:
            self.last_time_s = now_s
            self.last_wheel_yaw_rad = wheel_yaw
            return

        elapsed_s = now_s - self.last_time_s
        if elapsed_s <= 0.0:
            # Simulation time went back, so the controller or world was restarted.
            self.start_over()
            return

        wheel_turn = wrap_angle(wheel_yaw - self.last_wheel_yaw_rad)
        self.last_time_s = now_s
        self.last_wheel_yaw_rad = wheel_yaw

        speed = odom.twist.twist.linear.x
        is_still = (
            abs(speed) < STILL_SPEED_M_S
            and abs(odom.twist.twist.angular.z) < STILL_TURN_RAD_S
        )

        # The change in corrected heading is the turn the gyro saw in this step.
        heading_before = self.gyro.corrected_heading_rad
        self.gyro.update(imu.angular_velocity.z, elapsed_s, is_still)
        gyro_turn = self.gyro.corrected_heading_rad - heading_before

        if not self.gyro.is_calibrated:
            # Use the wheel pose until the gyro is ready, so the robot has a place.
            position = odom.pose.pose.position
            self.publish_pose(odom, position.x, position.y, wheel_yaw)
            return

        if self.fusion is None:
            self.fusion = HeadingFusion(wheel_yaw)
            self.x_m = odom.pose.pose.position.x
            self.y_m = odom.pose.pose.position.y
            self.next_report_s = now_s
            self.get_logger().info(
                f"Gyro bias: {self.gyro.bias_rad_s:.4f} rad/s. You can drive now."
            )
        else:
            heading_before = self.fusion.heading_rad
            turn = self.fusion.update(gyro_turn, wheel_turn, elapsed_s)
            self.slip_steps += self.fusion.is_slipping

            # Wheels give the distance; the fused heading gives the direction.
            middle_heading = heading_before + turn / 2.0
            self.x_m += speed * elapsed_s * math.cos(middle_heading)
            self.y_m += speed * elapsed_s * math.sin(middle_heading)

        self.publish_pose(odom, self.x_m, self.y_m, self.fusion.heading_rad)

        if now_s >= self.next_report_s:
            self.next_report_s = now_s + REPORT_PERIOD_S
            self.report(wheel_yaw)

    def publish_pose(
        self, odom: Odometry, x_m: float, y_m: float, heading_rad: float
    ) -> None:
        message = Odometry()
        message.header = odom.header
        message.child_frame_id = odom.child_frame_id
        message.pose.pose.position.x = x_m
        message.pose.pose.position.y = y_m
        message.pose.pose.orientation.z = math.sin(heading_rad / 2.0)
        message.pose.pose.orientation.w = math.cos(heading_rad / 2.0)
        message.twist.twist.linear.x = odom.twist.twist.linear.x
        self.publisher.publish(message)

        if self.publish_tf:
            transform = TransformStamped()
            transform.header = message.header
            transform.child_frame_id = message.child_frame_id
            transform.transform.translation.x = x_m
            transform.transform.translation.y = y_m
            transform.transform.rotation = message.pose.pose.orientation
            self.tf_broadcaster.sendTransform(transform)

    def report(self, wheel_yaw: float) -> None:
        wheels = math.degrees(wrap_angle(wheel_yaw))
        fused = math.degrees(wrap_angle(self.fusion.heading_rad))
        difference = math.degrees(wrap_angle(self.fusion.heading_rad - wheel_yaw))
        self.get_logger().info(
            f"wheels {wheels:7.2f} deg | fused {fused:7.2f} deg | "
            f"difference {difference:6.2f} deg | slip steps {self.slip_steps}"
        )
        self.slip_steps = 0


def main() -> None:
    rclpy.init()
    node = FusedOdometry()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
