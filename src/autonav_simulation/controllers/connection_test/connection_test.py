# External Webots controller and ROS 2 adapter, started manually from Ubuntu.
# /cmd_vel drives the wheels; encoders feed /odom and the odom -> base_link TF.
# A sonar-based guard filters forward requests and latches close-obstacle stops.
# /clock shares Webots simulation time with other ROS nodes.
# Front-left sonar responses are converted to metre readings on a ROS Range topic.
# After reloading the world, start Webots in Real-time before connecting this script.

from controller import Robot
from std_msgs.msg import String

import rclpy
from std_msgs.msg import String

import math
import time

from geometry_msgs.msg import Twist
from odometry import WheelOdometry

from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock

from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

from sensor_msgs.msg import Range
from tf2_ros import StaticTransformBroadcaster

from motion_guard import ForwardObstacleGuard

from sonar_filter import SonarMedianFilter

from rcl_interfaces.msg import ParameterDescriptor

from lidar_scan import to_ros_scan
from sensor_msgs.msg import LaserScan
from sensor_msgs.msg import Imu


# Attach to the robot selected by WEBOTS_CONTROLLER_URL.
robot = Robot()
time_step_ms = int(robot.getBasicTimeStep())

print(f"Connected to: {robot.getName()}", flush=True)
print(f"Simulation timestep: {time_step_ms} ms", flush=True)

rclpy.init()
print("Robot devices:", flush=True)

for index in range(robot.getNumberOfDevices()):
    device = robot.getDeviceByIndex(index)
    print(f"{index}: {device.getName()}", flush=True)

# Device names must match the Pioneer PROTO; these calls access existing devices.
left_motor = robot.getDevice("left wheel")
right_motor = robot.getDevice("right wheel")


left_encoder = robot.getDevice("left wheel sensor")
right_encoder = robot.getDevice("right wheel sensor")

# Sample every simulation step; terminal printing is throttled separately.
left_encoder.enable(time_step_ms)
right_encoder.enable(time_step_ms)

# so3 is the front-left sonar; its beam points about 10 degrees left of forward.
front_sonar = robot.getDevice("so3")
front_sonar.enable(time_step_ms)

# Only warehouse.wbt mounts a LiDAR; the sonar-test world still runs without one.
lidar = robot.getDevice("lidar")
if lidar is not None:
    lidar.enable(time_step_ms)

# Only warehouse.wbt mounts a gyro.
gyro = robot.getDevice("gyro")
if gyro is not None:
    gyro.enable(time_step_ms)

# Publishing every third 32 ms step gives about 10 scans per simulated second.
LIDAR_PUBLISH_STEPS = 3
lidar_step_count = 0

next_encoder_report_s = robot.getTime() + 1.0



print(
    f"Left wheel maximum speed: {left_motor.getMaxVelocity()} rad/s",
    flush=True,
)
print(
    f"Right wheel maximum speed: {right_motor.getMaxVelocity()} rad/s",
    flush=True,
)

node = rclpy.create_node("autonav_connection_test")

# Read once at startup so the reported parameter and guard use the same value.
stop_distance_m = node.declare_parameter(
    "stop_distance_m",
    0.35,
    descriptor=ParameterDescriptor(
        description="Forward sonar obstacle-stop threshold in metres.",
        read_only=True,
    ),
).value

node.get_logger().info(
    f"Configured stop distance: {stop_distance_m:.2f} m"
)

# Only one program may publish odom -> base_link; with fusion it is fused_odometry.py.
use_fusion = node.declare_parameter(
    "use_fusion",
    False,
    descriptor=ParameterDescriptor(
        description="Leave the odom to base_link transform to the fusion node.",
        read_only=True,
    ),
).value

# Pioneer geometry in metres; separation is between the wheel centres.
WHEEL_RADIUS_M = 0.0975
WHEEL_SEPARATION_M = 0.33
# Wall-clock command age limit, independent of simulation speed or pauses.
COMMAND_TIMEOUT_S = 0.5

# Latest requested body velocity: v [m/s], w [rad/s]; None means no valid command.
command = {"v": 0.0, "w": 0.0, "received_at": None}

odometry = WheelOdometry(WHEEL_RADIUS_M, WHEEL_SEPARATION_M)

motion_guard = ForwardObstacleGuard(
    stop_distance_m=stop_distance_m
)
last_guard_reason = None

# Five samples at 32 ms reject single outliers but add about 64 ms of delay.
sonar_filter = SonarMedianFilter(window_size=5)


def on_cmd_vel(message: Twist) -> None:
    v = message.linear.x
    w = message.angular.z

    # Reject NaN/infinity before they can reach the motor commands.
    if not math.isfinite(v) or not math.isfinite(w):
        command.update(v=0.0, w=0.0, received_at=None)
        return

    # Conservative learning limits; monotonic time measures elapsed wall time.
    command.update(
        v=max(-0.15, min(0.15, v)),
        w=max(-0.5, min(0.5, w)),
        received_at=time.monotonic(),
    )


# Depth 1 keeps the newest queued velocity request to limit command backlog.
subscription = node.create_subscription(
    Twist,
    "/cmd_vel",
    on_cmd_vel,
    1,
)



# Robot name is a simple connection diagnostic, separate from motion estimates.
publisher = node.create_publisher(
    String,
    "/autonav/robot_name",
    10,
)

odom_publisher = node.create_publisher(Odometry, "/odom", 10)
clock_publisher = node.create_publisher(Clock, "/clock", 10)
tf_broadcaster = TransformBroadcaster(node)

sonar_publisher = node.create_publisher(
    Range,
    "/autonav/sonar/front_left",
    10,
)

# Published beside the raw topic so the two can be compared.
filtered_sonar_publisher = node.create_publisher(
    Range,
    "/autonav/sonar/front_left_filtered",
    10,
)

lidar_publisher = node.create_publisher(LaserScan, "/scan", 10)

imu_publisher = node.create_publisher(Imu, "/imu/data", 10)

# The sensors are bolted to the robot, so these relationships are static.
static_tf_broadcaster = StaticTransformBroadcaster(node)

sonar_transform = TransformStamped()
sonar_transform.header.frame_id = "base_link"
sonar_transform.child_frame_id = "front_left_sonar"

# Model mounting position relative to our ground-level base_link origin [m].
sonar_transform.transform.translation.x = 0.1642
sonar_transform.transform.translation.y = 0.0285
sonar_transform.transform.translation.z = 0.0975 + 0.114

# Define the sensor frame with +X along its beam and +Z upward.
half_sensor_yaw = math.radians(10.0) / 2.0
sonar_transform.transform.rotation.z = math.sin(half_sensor_yaw)
sonar_transform.transform.rotation.w = math.cos(half_sensor_yaw)

lidar_transform = TransformStamped()
lidar_transform.header.frame_id = "base_link"
lidar_transform.child_frame_id = "lidar"

# Axle height plus the mounting height set in warehouse.wbt [m]; no rotation.
lidar_transform.transform.translation.z = 0.0975 + 0.205
lidar_transform.transform.rotation.w = 1.0

static_transforms = [sonar_transform]
if lidar is not None:
    static_transforms.append(lidar_transform)
static_tf_broadcaster.sendTransform(static_transforms)

last_odom_time_s = None

# Temporary uncertainty assumptions, to be measured later.
pose_covariance = [0.0] * 36
twist_covariance = [0.0] * 36

# Diagonal variances are ordered x, y, z, roll, pitch, yaw.
# Large values flag dimensions not estimated by planar wheel odometry.
for index, pose_variance, twist_variance in zip(
    (0, 7, 14, 21, 28, 35),
    (0.01, 0.01, 1e6, 1e6, 1e6, 0.04),
    (0.01, 1e6, 1e6, 1e6, 1e6, 0.04),
):
    pose_covariance[index] = pose_variance
    twist_covariance[index] = twist_variance

try:
    # Infinite position selects continuous velocity control; start with zero speed.
    for motor in (left_motor, right_motor):
        motor.setPosition(float("inf"))
        motor.setVelocity(0.0)

    # Unused values retained from the earlier timed-motion learning exercise.
    test_speed_rad_s = min(
        1.0,
        left_motor.getMaxVelocity(),
        right_motor.getMaxVelocity(),
    )

    motion_start_s = robot.getTime()
    while rclpy.ok() and robot.step(time_step_ms) != -1:
        # Handle a ready ROS callback without blocking the next Webots step.
        rclpy.spin_once(node, timeout_sec=0.0)

        raw_sonar = front_sonar.getValue()

        # Invert this model's response: 1024 at 0 m, decreasing to 0 at 5 m.
        if not math.isfinite(raw_sonar):
            sonar_distance_m = float("nan")
        elif raw_sonar <= 0.0:
            sonar_distance_m = float("inf")
        else:
            # Noise can exceed the near endpoint; clamp to the lookup-table range.
            bounded_response = min(raw_sonar, 1024.0)
            sonar_distance_m = 5.0 * (1.0 - bounded_response / 1024.0)

        # Update once per simulation step, even when no motion is requested.
        filtered_sonar_m = sonar_filter.update(sonar_distance_m)

        # This timeout is checked only while the simulation stepping loop executes.
        received_at = command["received_at"]
        fresh = (
            received_at is not None
            and time.monotonic() - received_at < COMMAND_TIMEOUT_S
        )

        v = command["v"] if fresh else 0.0
        w = command["w"] if fresh else 0.0

        # Apply the distance policy before converting body velocity to wheel rates.
        v, w, guard_reason = motion_guard.apply(v, w, filtered_sonar_m)

        # Log state changes rather than repeating the same message every step.
        if guard_reason != last_guard_reason:
            node.get_logger().info(f"Motion guard: {guard_reason}")
            last_guard_reason = guard_reason

        # Convert body motion to wheel rates [rad/s]. Positive yaw slows the left wheel.
        left_speed = (
            v - w * WHEEL_SEPARATION_M / 2.0
        ) / WHEEL_RADIUS_M

        right_speed = (
            v + w * WHEEL_SEPARATION_M / 2.0
        ) / WHEEL_RADIUS_M

        left_motor.setVelocity(left_speed)
        right_motor.setVelocity(right_speed)

        message = String()
        message.data = robot.getName()
        publisher.publish(message)

        # Encoders measure accumulated wheel angles, not the robot's body heading.
        left_angle_rad = left_encoder.getValue()
        right_angle_rad = right_encoder.getValue()

        now_s = robot.getTime()

        # Express Webots time as ROS seconds and nanoseconds.
        stamp_ns = round(now_s * 1_000_000_000)
        stamp = Time(
            sec=stamp_ns // 1_000_000_000,
            nanosec=stamp_ns % 1_000_000_000,
        )
        clock_publisher.publish(Clock(clock=stamp))

        sonar_message = Range()
        sonar_message.header.stamp = stamp
        sonar_message.header.frame_id = "front_left_sonar"
        sonar_message.radiation_type = Range.ULTRASOUND

        # This Webots model casts one ray, so we describe a beam with zero width.
        sonar_message.field_of_view = 0.0
        sonar_message.min_range = 0.0
        sonar_message.max_range = 5.0
        sonar_message.range = sonar_distance_m

        sonar_publisher.publish(sonar_message)

        # Same beam, frame and timestamp; only the distance differs.
        sonar_message.range = filtered_sonar_m
        filtered_sonar_publisher.publish(sonar_message)

        if gyro is not None:
            imu_message = Imu()
            imu_message.header.stamp = stamp

            # Its axes match the robot body, which turns at one rate everywhere.
            imu_message.header.frame_id = "base_link"
            rate_x, rate_y, rate_z = gyro.getValues()
            imu_message.angular_velocity.x = rate_x
            imu_message.angular_velocity.y = rate_y
            imu_message.angular_velocity.z = rate_z

            # ROS convention: -1 means this IMU does not measure that quantity.
            imu_message.orientation_covariance[0] = -1.0
            imu_message.linear_acceleration_covariance[0] = -1.0
            imu_publisher.publish(imu_message)

        lidar_step_count += 1
        if lidar is not None and lidar_step_count % LIDAR_PUBLISH_STEPS == 0:
            ranges, angle_min, angle_max, angle_increment = to_ros_scan(
                lidar.getRangeImage(), lidar.getFov()
            )

            scan_message = LaserScan()
            scan_message.header.stamp = stamp
            scan_message.header.frame_id = "lidar"
            scan_message.angle_min = angle_min
            scan_message.angle_max = angle_max
            scan_message.angle_increment = angle_increment
            scan_message.scan_time = LIDAR_PUBLISH_STEPS * time_step_ms / 1000.0
            scan_message.range_min = lidar.getMinRange()
            scan_message.range_max = lidar.getMaxRange()
            scan_message.ranges = ranges
            lidar_publisher.publish(scan_message)

        # Preserve the last valid baseline if sensors return invalid samples.
        if not (
            math.isfinite(left_angle_rad)
            and math.isfinite(right_angle_rad)
        ):
            continue

        # A world reset invalidates encoder history; require a fresh controller run.
        if (
            last_odom_time_s is not None
            and now_s <= last_odom_time_s
        ):
            raise RuntimeError(
                "Simulation time reset: restart the controller."
            )

        wheel_step = odometry.update(
            left_angle_rad,
            right_angle_rad,
        )

        previous_time_s = last_odom_time_s
        last_odom_time_s = now_s

        # The first reading only establishes the baseline.
        if wheel_step is None or previous_time_s is None:
            continue

        # Estimate velocity from encoder changes and simulated elapsed time.
        elapsed_s = now_s - previous_time_s
        forward_step_m, turn_step_rad = wheel_step

        linear_velocity = forward_step_m / elapsed_s
        angular_velocity = turn_step_rad / elapsed_s

        # Pose is in fixed local odom; twist uses the moving robot's base_link axes.
        odom_message = Odometry()
        odom_message.header.stamp = stamp
        odom_message.header.frame_id = "odom"
        odom_message.child_frame_id = "base_link"

        odom_message.pose.pose.position.x = odometry.x_m
        odom_message.pose.pose.position.y = odometry.y_m

        # Represent planar heading as a quaternion.
        half_heading = odometry.yaw_rad / 2.0
        odom_message.pose.pose.orientation.z = math.sin(half_heading)
        odom_message.pose.pose.orientation.w = math.cos(half_heading)

        odom_message.twist.twist.linear.x = linear_velocity
        odom_message.twist.twist.angular.z = angular_velocity

        odom_message.pose.covariance = pose_covariance
        odom_message.twist.covariance = twist_covariance

        odom_publisher.publish(odom_message)

        # TF shares the same estimate, frames and timestamp as /odom with ROS tools.
        transform = TransformStamped()

        transform.header = odom_message.header
        transform.child_frame_id = odom_message.child_frame_id

        transform.transform.translation.x = odom_message.pose.pose.position.x
        transform.transform.translation.y = odom_message.pose.pose.position.y
        transform.transform.translation.z = odom_message.pose.pose.position.z

        transform.transform.rotation = odom_message.pose.pose.orientation

        if not use_fusion:
            tf_broadcaster.sendTransform(transform)

        # Limit console output only; odometry and ROS publishing remain per valid step.
        if now_s >= next_encoder_report_s:
            print(
                f"x={odometry.x_m:.3f} m | "
                f"y={odometry.y_m:.3f} m | "
                f"Heading={math.degrees(odometry.yaw_rad):.1f} deg | "
                f"v={linear_velocity:.3f} m/s | "
                f"w={angular_velocity:.3f} rad/s",
                flush=True,
            )
            next_encoder_report_s = now_s + 1.0
except KeyboardInterrupt:
    pass

finally:
    # Request a stop before disconnecting; the final step applies motor commands.
    # That step waits if Webots is paused.
    left_motor.setVelocity(0.0)
    right_motor.setVelocity(0.0)
    robot.step(time_step_ms)

    node.destroy_node()
    rclpy.try_shutdown()
