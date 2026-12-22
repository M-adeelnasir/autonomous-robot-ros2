from controller import Robot
from std_msgs.msg import String

import rclpy
from std_msgs.msg import String

import math
import time

from geometry_msgs.msg import Twist


robot = Robot()
time_step_ms = int(robot.getBasicTimeStep())

print(f"Connected to: {robot.getName()}", flush=True)
print(f"Simulation timestep: {time_step_ms} ms", flush=True)

rclpy.init()
print("Robot devices:", flush=True)

for index in range(robot.getNumberOfDevices()):
    device = robot.getDeviceByIndex(index)
    print(f"{index}: {device.getName()}", flush=True)

left_motor = robot.getDevice("left wheel")
right_motor = robot.getDevice("right wheel")


left_encoder = robot.getDevice("left wheel sensor")
right_encoder = robot.getDevice("right wheel sensor")

left_encoder.enable(time_step_ms)
right_encoder.enable(time_step_ms)

next_encoder_report_s = robot.getTime() + 1.0

start_left_angle_rad = None
start_right_angle_rad = None



print(
    f"Left wheel maximum speed: {left_motor.getMaxVelocity()} rad/s",
    flush=True,
)
print(
    f"Right wheel maximum speed: {right_motor.getMaxVelocity()} rad/s",
    flush=True,
)

node = rclpy.create_node("autonav_connection_test")


WHEEL_RADIUS_M = 0.0975
WHEEL_SEPARATION_M = 0.33
COMMAND_TIMEOUT_S = 0.5

command = {"v": 0.0, "w": 0.0, "received_at": None}


def on_cmd_vel(message: Twist) -> None:
    v = message.linear.x
    w = message.angular.z

    if not math.isfinite(v) or not math.isfinite(w):
        command.update(v=0.0, w=0.0, received_at=None)
        return

    command.update(
        v=max(-0.15, min(0.15, v)),
        w=max(-0.5, min(0.5, w)),
        received_at=time.monotonic(),
    )


subscription = node.create_subscription(
    Twist,
    "/cmd_vel",
    on_cmd_vel,
    1,
)



publisher = node.create_publisher(
    String,
    "/autonav/robot_name",
    10,
)

try:
    for motor in (left_motor, right_motor):
        motor.setPosition(float("inf"))
        motor.setVelocity(0.0)

    test_speed_rad_s = min(
        1.0,
        left_motor.getMaxVelocity(),
        right_motor.getMaxVelocity(),
    )

    motion_start_s = robot.getTime()
    while rclpy.ok() and robot.step(time_step_ms) != -1:
        rclpy.spin_once(node, timeout_sec=0.0)

        received_at = command["received_at"]
        fresh = (
            received_at is not None
            and time.monotonic() - received_at < COMMAND_TIMEOUT_S
        )

        v = command["v"] if fresh else 0.0
        w = command["w"] if fresh else 0.0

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
        
        left_angle_rad = left_encoder.getValue()
        right_angle_rad = right_encoder.getValue()
        

        now_s = robot.getTime()
        
        if not (
            math.isfinite(left_angle_rad)
            and math.isfinite(right_angle_rad)
        ):
            continue

        if start_left_angle_rad is None:
            start_left_angle_rad = left_angle_rad
            start_right_angle_rad = right_angle_rad

        left_travel_m = WHEEL_RADIUS_M * (
            left_angle_rad - start_left_angle_rad
        )

        right_travel_m = WHEEL_RADIUS_M * (
            right_angle_rad - start_right_angle_rad
        )
        
        centre_travel_m = (left_travel_m + right_travel_m) / 2.0

        heading_change_rad = (
            right_travel_m - left_travel_m
        ) / WHEEL_SEPARATION_M

        if now_s >= next_encoder_report_s:
            print(
                f"L={left_travel_m:.3f} m | "
                f"R={right_travel_m:.3f} m | "
                f"Centre={centre_travel_m:.3f} m | "
                f"Turn={math.degrees(heading_change_rad):.1f} deg",
                flush=True,
            )
            next_encoder_report_s = now_s + 1.0
            

            
            
            

except KeyboardInterrupt:
    pass

finally:
    left_motor.setVelocity(0.0)
    right_motor.setVelocity(0.0)
    robot.step(time_step_ms)

    node.destroy_node()
    rclpy.try_shutdown()