#!/usr/bin/env python3
# Draws the map while it corrects the robot's place on it (SLAM, see slam.py).
# Publishes /map, and the correction as map -> odom in TF. For RViz it also shows the key
# poses and loops on /slam_graph, and the map without any loops on /map_without_slam.
# The /autonav/save_map service saves the corrected map, as with the normal mapper.
# It never commands the robot. Do not run the mapper or a localizer at the same time.

import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker

from drive_recording import DISTANCE_ERROR, DRIFT_RAD_PER_M
from mapper import Mapper, latest_only
from pose_graph import step_between, take_step
from slam import Pose, Scan, Slam, draw_map, draw_scan

# Drawing the whole map again takes longer when the drive is longer. Spend at most about
# one fifth of the time on it.
REST_AFTER_DRAWING = 4.0


class SlamMapper(Mapper):
    map_frame = "map"

    def __init__(self) -> None:
        super().__init__("autonav_slam")
        self.slam = Slam()
        self.grid_without_slam = self.make_grid()

        # Webots wheels are almost perfect, so there is little to correct. With drift on,
        # SLAM sees worse wheels, but the robot itself drives as before.
        self.add_drift = self.declare_parameter("drift", False).value
        self.last_odometry = None
        self.drifted = np.zeros(3)

        self.must_redraw = False
        self.next_drawing_s = 0.0
        self.tf_broadcaster = TransformBroadcaster(self)
        self.without_publisher = self.create_publisher(
            OccupancyGrid, "/map_without_slam", latest_only()
        )
        self.graph_publisher = self.create_publisher(Marker, "/slam_graph", 10)
        if self.add_drift:
            self.get_logger().info("Drift is on: SLAM gets worse wheels on purpose.")

    def use_scan(self, pose: Pose, message: LaserScan) -> None:
        odometry = self.with_drift(np.array(pose)) if self.add_drift else np.array(pose)
        scan = Scan(
            list(message.ranges),
            message.angle_min,
            message.angle_increment,
            message.range_min,
            message.range_max,
        )

        loops = self.slam.add_scan(odometry, scan)
        if loops is not None:
            # A new key pose. Without a loop, only the new scan has to be drawn.
            draw_scan(self.grid, self.slam.poses[-1], scan)
            draw_scan(self.grid_without_slam, odometry, scan)
            self.scans_added += 1
            if loops:
                self.must_redraw = True
                self.report(loops, odometry)
            self.publish_graph()
        self.publish_correction(message, np.array(pose), odometry)

    def with_drift(self, pose: np.ndarray) -> np.ndarray:
        # The same wheel mistakes as in the test of the localization methods.
        if self.last_odometry is None:
            self.drifted = pose
        else:
            step = step_between(self.last_odometry, pose)
            step[2] += DRIFT_RAD_PER_M * math.hypot(step[0], step[1])
            step[:2] *= 1.0 + DISTANCE_ERROR
            self.drifted = take_step(self.drifted, step)
        self.last_odometry = pose
        return self.drifted

    def report(self, loops: list, odometry: np.ndarray) -> None:
        moved_m = math.dist(self.slam.place(odometry)[:2], odometry[:2])
        old = ", ".join(str(loop.old) for loop in loops)
        print(
            f"LOOP: key pose {loops[-1].new} is near {old} | {len(self.slam.loops)} loops | "
            f"correction now {moved_m * 100:.0f} cm",
            flush=True,
        )

    def publish_map(self) -> None:
        now_s = time.monotonic()
        if self.must_redraw and now_s >= self.next_drawing_s:
            self.redraw()
            spent_s = time.monotonic() - now_s
            self.next_drawing_s = time.monotonic() + REST_AFTER_DRAWING * spent_s
        super().publish_map()
        if self.scans_added:
            self.without_publisher.publish(self.to_message(self.grid_without_slam))

    def redraw(self) -> None:
        self.grid = self.make_grid()
        draw_map(self.grid, self.slam.poses, self.slam.scans)
        self.must_redraw = False

    def on_save_map(self, request, response):
        if self.must_redraw:
            self.redraw()
        if not self.slam.loops:
            self.get_logger().warning(
                "No loop was found, so this map is not corrected. "
                "Drive back to a place where the robot was before."
            )
        return super().on_save_map(request, response)

    def publish_correction(
        self, scan: LaserScan, pose: np.ndarray, odometry: np.ndarray
    ) -> None:
        # map -> odom is the robot's place on the map, minus what odometry already says.
        place = self.slam.place(odometry)
        x_m, y_m, heading = take_step(place, step_between(pose, np.zeros(3))).tolist()
        message = TransformStamped()
        message.header.stamp = scan.header.stamp
        message.header.frame_id = self.map_frame
        message.child_frame_id = "odom"
        message.transform.translation.x = x_m
        message.transform.translation.y = y_m
        message.transform.rotation.z = math.sin(heading / 2.0)
        message.transform.rotation.w = math.cos(heading / 2.0)
        self.tf_broadcaster.sendTransform(message)

    def publish_graph(self) -> None:
        places = [Point(x=x, y=y, z=0.05) for x, y, _ in self.slam.poses.tolist()]
        self.publish_marker(0, Marker.SPHERE_LIST, places, (1.0, 0.44, 0.35), 0.08)
        self.publish_marker(1, Marker.LINE_STRIP, places, (1.0, 0.44, 0.35), 0.02)
        ends = [places[i] for loop in self.slam.loops for i in (loop.old, loop.new)]
        self.publish_marker(2, Marker.LINE_LIST, ends, (0.1, 0.5, 1.0), 0.02)

    def publish_marker(self, number: int, kind: int, points: list, colour, size: float):
        if len(points) < 2:
            return
        marker = Marker()
        marker.header.frame_id = self.map_frame
        marker.ns = "slam"
        marker.id = number
        marker.type = kind
        marker.points = points
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = size
        marker.color.r, marker.color.g, marker.color.b = colour
        marker.color.a = 1.0
        self.graph_publisher.publish(marker)


def main() -> None:
    rclpy.init()
    slam_mapper = SlamMapper()
    try:
        rclpy.spin(slam_mapper)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        slam_mapper.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
