"""Bounded live check of heartbeat, simulation time and publisher ownership."""

import argparse
import json
import math
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock


def main(args: list[str] | None = None) -> int:
    """Check a running fixture; a monotonic wall-time deadline bounds failures."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout", type=float, default=30.0)
    options = parser.parse_args(args)
    if not math.isfinite(options.timeout) or options.timeout <= 0.0:
        parser.error("--timeout must be finite and positive")

    rclpy.init(args=[])
    node = rclpy.create_node("autonav_bridge_check", use_global_arguments=False)
    heartbeats: list[tuple[int, int]] = []
    clocks: list[int] = []
    errors: list[str] = []

    def heartbeat(message: DiagnosticArray) -> None:
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        for status in message.status:
            if status.name != "autonav/webots_bridge":
                continue
            if status.hardware_id != "autonav_pioneer" or status.level != DiagnosticStatus.OK:
                errors.append("Unexpected robot identity or non-OK bridge status")
                return
            values = {item.key: item.value for item in status.values}
            try:
                steps = int(values["step_count"])
            except (KeyError, ValueError):
                errors.append("Missing or invalid step_count")
                return
            heartbeats.append((stamp_ns, steps))

    def clock(message: Clock) -> None:
        clocks.append(message.clock.sec * 1_000_000_000 + message.clock.nanosec)

    node.create_subscription(DiagnosticArray, "/autonav/simulation/heartbeat", heartbeat, 1)
    node.create_subscription(
        Clock, "/clock", clock,
        QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
    )
    deadline = time.monotonic() + options.timeout
    passed = False
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if errors:
                break
            if len(heartbeats) >= 3 and len(clocks) >= 10:
                heartbeat_progress = all(
                    b[0] > a[0] and b[1] > a[1]
                    for a, b in zip(heartbeats, heartbeats[1:])
                )
                clock_progress = all(b > a for a, b in zip(clocks, clocks[1:]))
                clock_publishers = node.get_publishers_info_by_topic("/clock")
                probe_publishers = node.get_publishers_info_by_topic(
                    "/autonav/simulation/heartbeat"
                )
                passed = (
                    heartbeat_progress and clock_progress
                    and len(clock_publishers) == 1
                    and clock_publishers[0].node_name == "Ros2Supervisor"
                    and len(probe_publishers) == 1
                    and probe_publishers[0].node_name == "autonav_bridge_probe"
                )
                if passed:
                    break
        result = {
            "passed": passed,
            "heartbeat_messages": len(heartbeats),
            "clock_messages": len(clocks),
            "heartbeat_stamps_ns": [stamp for stamp, _ in heartbeats],
            "step_counts": [steps for _, steps in heartbeats],
            "clock_publishers": len(node.get_publishers_info_by_topic("/clock")),
            "heartbeat_publishers": len(node.get_publishers_info_by_topic(
                "/autonav/simulation/heartbeat"
            )),
            "errors": errors,
        }
        print(json.dumps(result, indent=2))
        return 0 if passed else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
