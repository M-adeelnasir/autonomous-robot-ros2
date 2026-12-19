"""Publish evidence that the external Pioneer controller is stepping."""

import math
from typing import Any

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time


class BridgeProbe:
    """Webots Python plugin; the driver owns the simulation step loop."""

    def init(self, webots_node: Any, properties: dict[str, str]) -> None:
        """Attach to the robot and create a diagnostic publisher."""
        self.robot = webots_node.robot
        self.period_s = float(properties.get("heartbeat_period_s", "1.0"))
        if not math.isfinite(self.period_s) or self.period_s <= 0.0:
            raise ValueError("heartbeat_period_s must be finite and positive")
        if not rclpy.ok():
            # Embedded Python must leave signal ownership with the C++ driver.
            rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node(
            "autonav_bridge_probe",
            use_global_arguments=False,
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.publisher = self.node.create_publisher(
            DiagnosticArray,
            "/autonav/simulation/heartbeat",
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            ),
        )
        self.last_publish_s = -math.inf
        self.step_count = 0
        self.node.get_logger().info(
            f"Connected to {self.robot.getName()}; no motor commands are enabled."
        )

    def step(self) -> None:
        """Publish a simulation-timed heartbeat without advancing physics."""
        rclpy.spin_once(self.node, timeout_sec=0.0)
        self.step_count += 1
        now_s = self.robot.getTime()
        if 0.0 <= now_s - self.last_publish_s < self.period_s:
            return
        message = DiagnosticArray()
        message.header.stamp = Time(seconds=now_s).to_msg()
        message.status = [
            DiagnosticStatus(
                level=DiagnosticStatus.OK,
                name="autonav/webots_bridge",
                message="Controller connected and stepping",
                hardware_id=self.robot.getName(),
                values=[
                    KeyValue(key="simulation_time_s", value=f"{now_s:.6f}"),
                    KeyValue(key="step_count", value=str(self.step_count)),
                ],
            )
        ]
        self.publisher.publish(message)
        self.last_publish_s = now_s
