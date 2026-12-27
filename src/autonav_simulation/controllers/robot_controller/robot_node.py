# The robot's ROS side: parameters, the /cmd_vel subscription and all publishers.
# It only turns values into ROS messages; it makes no driving decisions.

import math
from collections.abc import Callable

from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, LaserScan, Range
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from differential_drive import WHEEL_RADIUS_M
from lidar_scan import LidarScan
from odometry import WheelOdometry
from sonar import MAX_RANGE_M

# Diagonal variances are ordered x, y, z, roll, pitch, yaw. They are rough guesses.
# Large values mark directions that flat wheel odometry cannot measure.
POSE_VARIANCES = (0.01, 0.01, 1e6, 1e6, 1e6, 0.04)
TWIST_VARIANCES = (0.01, 1e6, 1e6, 1e6, 1e6, 0.04)


def to_stamp(time_s: float) -> Time:
    # ROS stores time as whole seconds plus nanoseconds.
    nanoseconds = round(time_s * 1_000_000_000)
    return Time(
        sec=nanoseconds // 1_000_000_000,
        nanosec=nanoseconds % 1_000_000_000,
    )


def to_covariance(variances: tuple[float, ...]) -> list[float]:
    # A 6 x 6 table stored as 36 numbers; every seventh one is on the diagonal.
    covariance = [0.0] * 36
    covariance[::7] = variances
    return covariance


class RobotNode(Node):
    def __init__(self, has_lidar: bool) -> None:
        super().__init__("autonav_robot_controller")
        self.read_parameters()

        self.name_publisher = self.create_publisher(String, "/autonav/robot_name", 10)
        self.clock_publisher = self.create_publisher(Clock, "/clock", 10)
        self.odom_publisher = self.create_publisher(Odometry, "/odom", 10)
        self.scan_publisher = self.create_publisher(LaserScan, "/scan", 10)
        self.imu_publisher = self.create_publisher(Imu, "/imu/data", 10)

        # Only for scoring the localization; nothing that drives may listen to it.
        self.truth_publisher = self.create_publisher(PoseStamped, "/ground_truth", 10)

        # Raw and filtered sonar are published side by side for comparison.
        self.sonar_publisher = self.create_publisher(
            Range, "/autonav/sonar/front_left", 10
        )
        self.filtered_sonar_publisher = self.create_publisher(
            Range, "/autonav/sonar/front_left_filtered", 10
        )

        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)
        self.publish_sensor_positions(has_lidar)

        self.pose_covariance = to_covariance(POSE_VARIANCES)
        self.twist_covariance = to_covariance(TWIST_VARIANCES)

    def read_parameters(self) -> None:
        # Read once at startup, so ROS always shows the values really in use.
        self.stop_distance_m = self.declare_parameter(
            "stop_distance_m",
            0.35,
            descriptor=ParameterDescriptor(
                description="Forward sonar obstacle-stop threshold in metres.",
                read_only=True,
            ),
        ).value

        # Only one program may publish odom -> base_link; with fusion it is
        # fused_odometry.py.
        self.use_fusion = self.declare_parameter(
            "use_fusion",
            False,
            descriptor=ParameterDescriptor(
                description="Leave the odom to base_link transform to the fusion node.",
                read_only=True,
            ),
        ).value

        self.get_logger().info(
            f"Configured stop distance: {self.stop_distance_m:.2f} m"
        )

    def listen_for_commands(self, on_command: Callable[[float, float], None]) -> None:
        def on_cmd_vel(message: Twist) -> None:
            on_command(message.linear.x, message.angular.z)

        # Depth 1 keeps only the newest request, so old ones cannot pile up.
        self.create_subscription(Twist, "/cmd_vel", on_cmd_vel, 1)

    def publish_sensor_positions(self, has_lidar: bool) -> None:
        # The sensors are bolted to the robot, so these transforms never change.
        # Positions are metres from base_link, which sits on the ground.
        sonar = TransformStamped()
        sonar.header.frame_id = "base_link"
        sonar.child_frame_id = "front_left_sonar"
        sonar.transform.translation.x = 0.1642
        sonar.transform.translation.y = 0.0285
        sonar.transform.translation.z = WHEEL_RADIUS_M + 0.114

        # The sonar's +X axis points along its beam, 10 degrees to the left.
        half_yaw = math.radians(10.0) / 2.0
        sonar.transform.rotation.z = math.sin(half_yaw)
        sonar.transform.rotation.w = math.cos(half_yaw)
        transforms = [sonar]

        if has_lidar:
            # Axle height plus the mounting height set in warehouse.wbt.
            lidar = TransformStamped()
            lidar.header.frame_id = "base_link"
            lidar.child_frame_id = "lidar"
            lidar.transform.translation.z = WHEEL_RADIUS_M + 0.205
            lidar.transform.rotation.w = 1.0
            transforms.append(lidar)

        self.static_tf_broadcaster.sendTransform(transforms)

    def publish_robot_name(self, name: str) -> None:
        # A simple sign that the connection to Webots is alive.
        self.name_publisher.publish(String(data=name))

    def publish_clock(self, time_s: float) -> None:
        # Shares Webots time, so every ROS program uses the same clock.
        self.clock_publisher.publish(Clock(clock=to_stamp(time_s)))

    def publish_sonar(
        self, time_s: float, distance_m: float, filtered_m: float
    ) -> None:
        message = Range()
        message.header.stamp = to_stamp(time_s)
        message.header.frame_id = "front_left_sonar"
        message.radiation_type = Range.ULTRASOUND

        # This Webots model casts one ray, so the beam has no width.
        message.field_of_view = 0.0
        message.min_range = 0.0
        message.max_range = MAX_RANGE_M

        message.range = distance_m
        self.sonar_publisher.publish(message)

        message.range = filtered_m
        self.filtered_sonar_publisher.publish(message)

    def publish_gyro(self, time_s: float, rates: tuple[float, float, float]) -> None:
        message = Imu()
        message.header.stamp = to_stamp(time_s)

        # Its axes match the robot body, which turns at one rate everywhere.
        message.header.frame_id = "base_link"
        message.angular_velocity.x = rates[0]
        message.angular_velocity.y = rates[1]
        message.angular_velocity.z = rates[2]

        # ROS convention: -1 means this IMU does not measure that quantity.
        message.orientation_covariance[0] = -1.0
        message.linear_acceleration_covariance[0] = -1.0
        self.imu_publisher.publish(message)

    def publish_ground_truth(
        self, time_s: float, pose: tuple[float, float, float]
    ) -> None:
        # In distribution_center.wbt the Webots origin is also the origin of the map.
        x_m, y_m, yaw_rad = pose
        message = PoseStamped()
        message.header.stamp = to_stamp(time_s)
        message.header.frame_id = "map"
        message.pose.position.x = x_m
        message.pose.position.y = y_m
        message.pose.orientation.z = math.sin(yaw_rad / 2.0)
        message.pose.orientation.w = math.cos(yaw_rad / 2.0)
        self.truth_publisher.publish(message)

    def publish_scan(self, time_s: float, scan: LidarScan, period_s: float) -> None:
        message = LaserScan()
        message.header.stamp = to_stamp(time_s)
        message.header.frame_id = "lidar"
        message.angle_min = scan.angle_min_rad
        message.angle_max = scan.angle_max_rad
        message.angle_increment = scan.angle_increment_rad
        message.scan_time = period_s
        message.range_min = scan.range_min_m
        message.range_max = scan.range_max_m
        message.ranges = scan.ranges
        self.scan_publisher.publish(message)

    def publish_odometry(
        self, time_s: float, odometry: WheelOdometry, v: float, w: float
    ) -> None:
        # The pose is in the fixed odom frame; the speeds use the robot's own axes.
        message = Odometry()
        message.header.stamp = to_stamp(time_s)
        message.header.frame_id = "odom"
        message.child_frame_id = "base_link"

        message.pose.pose.position.x = odometry.x_m
        message.pose.pose.position.y = odometry.y_m

        # A heading on flat ground, written as a quaternion.
        half_yaw = odometry.yaw_rad / 2.0
        message.pose.pose.orientation.z = math.sin(half_yaw)
        message.pose.pose.orientation.w = math.cos(half_yaw)

        message.twist.twist.linear.x = v
        message.twist.twist.angular.z = w

        message.pose.covariance = self.pose_covariance
        message.twist.covariance = self.twist_covariance
        self.odom_publisher.publish(message)

        if not self.use_fusion:
            self.publish_robot_transform(message)

    def publish_robot_transform(self, odometry: Odometry) -> None:
        # The same pose as /odom, in the form RViz and the mapper ask for.
        transform = TransformStamped()
        transform.header = odometry.header
        transform.child_frame_id = odometry.child_frame_id
        transform.transform.translation.x = odometry.pose.pose.position.x
        transform.transform.translation.y = odometry.pose.pose.position.y
        transform.transform.rotation = odometry.pose.pose.orientation
        self.tf_broadcaster.sendTransform(transform)
