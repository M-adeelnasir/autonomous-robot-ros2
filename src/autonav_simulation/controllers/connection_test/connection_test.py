from controller import Robot
from std_msgs.msg import String

import rclpy
from std_msgs.msg import String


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

print(
    f"Left wheel maximum speed: {left_motor.getMaxVelocity()} rad/s",
    flush=True,
)
print(
    f"Right wheel maximum speed: {right_motor.getMaxVelocity()} rad/s",
    flush=True,
)

node = rclpy.create_node("autonav_connection_test")

def on_test_command(message: String) -> None:
    print(f"Received ROS message: {message.data}", flush=True)


subscription = node.create_subscription(
    String,
    "/autonav/test_command",
    on_test_command,
    10,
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
        
        elapsed_s = robot.getTime() - motion_start_s
        if elapsed_s < 2.0:
            wheel_speed_rad_s = test_speed_rad_s
        else:
            wheel_speed_rad_s = 0.0
        left_motor.setVelocity(wheel_speed_rad_s)
        right_motor.setVelocity(wheel_speed_rad_s)
        
        
        rclpy.spin_once(node, timeout_sec=0.0)
        message = String()
        message.data = robot.getName()
        publisher.publish(message)

except KeyboardInterrupt:
    pass

finally:
    left_motor.setVelocity(0.0)
    right_motor.setVelocity(0.0)
    robot.step(time_step_ms)

    node.destroy_node()
    rclpy.try_shutdown()