# The only file that talks to Webots: motors, wheel sensors, sonar, LiDAR and gyro.
# It returns readings in metres, radians and seconds, so other files need no Webots.

from controller import Robot

from lidar_scan import LidarScan, to_ros_scan
from sonar import response_to_metres


class PioneerHardware:
    def __init__(self) -> None:
        # Attach to the robot selected by WEBOTS_CONTROLLER_URL.
        self.robot = Robot()
        self.time_step_ms = int(self.robot.getBasicTimeStep())

        # Device names must match the Pioneer PROTO.
        self.left_motor = self.robot.getDevice("left wheel")
        self.right_motor = self.robot.getDevice("right wheel")
        self.left_encoder = self.robot.getDevice("left wheel sensor")
        self.right_encoder = self.robot.getDevice("right wheel sensor")

        # so3 is the front-left sonar; its beam points about 10 degrees left.
        self.sonar = self.robot.getDevice("so3")

        # Only warehouse.wbt mounts these two; other worlds still run without them.
        self.lidar = self.robot.getDevice("lidar")
        self.gyro = self.robot.getDevice("gyro")

        # Perfect sensors that exist only in simulation, in distribution_center.wbt.
        # They are for scoring the localization; no driving code may use them.
        self.true_position = self.robot.getDevice("true position")
        self.true_heading = self.robot.getDevice("true heading")

        for sensor in (
            self.left_encoder,
            self.right_encoder,
            self.sonar,
            self.lidar,
            self.gyro,
            self.true_position,
            self.true_heading,
        ):
            if sensor is not None:
                sensor.enable(self.time_step_ms)

    @property
    def name(self) -> str:
        return self.robot.getName()

    @property
    def time_s(self) -> float:
        return self.robot.getTime()

    @property
    def has_lidar(self) -> bool:
        return self.lidar is not None

    @property
    def has_gyro(self) -> bool:
        return self.gyro is not None

    @property
    def has_ground_truth(self) -> bool:
        return self.true_position is not None and self.true_heading is not None

    def print_details(self) -> None:
        print(f"Connected to: {self.name}", flush=True)
        print(f"Simulation timestep: {self.time_step_ms} ms", flush=True)

        print("Robot devices:", flush=True)
        for index in range(self.robot.getNumberOfDevices()):
            device = self.robot.getDeviceByIndex(index)
            print(f"{index}: {device.getName()}", flush=True)

        for side, motor in (("Left", self.left_motor), ("Right", self.right_motor)):
            print(
                f"{side} wheel maximum speed: {motor.getMaxVelocity()} rad/s",
                flush=True,
            )

    def step(self) -> bool:
        # Waits while Webots is paused; False means the simulation has ended.
        return self.robot.step(self.time_step_ms) != -1

    def start_motors(self) -> None:
        # An infinite target position makes a motor follow a speed instead.
        for motor in (self.left_motor, self.right_motor):
            motor.setPosition(float("inf"))
            motor.setVelocity(0.0)

    def set_wheel_speeds(self, left_rad_s: float, right_rad_s: float) -> None:
        self.left_motor.setVelocity(left_rad_s)
        self.right_motor.setVelocity(right_rad_s)

    def stop(self) -> None:
        # Webots applies the stop during one more step, which waits if it is paused.
        self.set_wheel_speeds(0.0, 0.0)
        self.robot.step(self.time_step_ms)

    def read_wheel_angles(self) -> tuple[float, float]:
        # Total angle each wheel has turned [rad], not the robot's heading.
        return self.left_encoder.getValue(), self.right_encoder.getValue()

    def read_sonar_m(self) -> float:
        return response_to_metres(self.sonar.getValue())

    def read_gyro(self) -> tuple[float, float, float]:
        # Turning speed about the robot's x, y and z axes [rad/s].
        rate_x, rate_y, rate_z = self.gyro.getValues()
        return rate_x, rate_y, rate_z

    def read_ground_truth(self) -> tuple[float, float, float]:
        # The exact x [m], y [m] and heading [rad] in the Webots world.
        x_m, y_m, _ = self.true_position.getValues()
        _, _, yaw_rad = self.true_heading.getRollPitchYaw()
        return x_m, y_m, yaw_rad

    def read_scan(self) -> LidarScan:
        ranges, angle_min, angle_max, increment = to_ros_scan(
            self.lidar.getRangeImage(), self.lidar.getFov()
        )
        return LidarScan(
            ranges=ranges,
            angle_min_rad=angle_min,
            angle_max_rad=angle_max,
            angle_increment_rad=increment,
            range_min_m=self.lidar.getMinRange(),
            range_max_m=self.lidar.getMaxRange(),
        )
