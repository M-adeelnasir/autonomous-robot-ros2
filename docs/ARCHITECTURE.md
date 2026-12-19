# Architecture

## Implemented now

Two packages implement the stationary integration proof:

- autonav_simulation contains the pinned Pioneer world, Python heartbeat plugin,
  controller process-group containment, live checker and focused tests.
- autonav_bringup composes Windows Webots and two external WSL controllers.

The Pioneer bridge creates autonav_pioneer and autonav_bridge_probe ROS nodes.
The upstream Ros2Supervisor node publishes the sole /clock. The probe publishes
/autonav/simulation/heartbeat as diagnostic_msgs/msg/DiagnosticArray.
The checker is a short-lived ROS node. No AutoNav custom services/actions or
velocity-command interface exist yet.

Webots and the controllers communicate over TCP on port 1235. Host detection
uses the WSL default gateway, with an explicit IPv4 override. A managed controller
process group contains the upstream wrapper and descendants; forced cleanup is
currently required at shutdown. See MILESTONE_1_2.md and TESTING.md.

Heartbeat QoS is reliable, depth 1 and volatile. The upstream supervisor uses a
reliable /clock publisher; the checker accepts best-effort clock delivery.
No TF, odometry, LiDAR or IMU contract has been implemented in this milestone.

## Agreed direction

One differential-drive Pioneer 3-DX in a Webots warehouse, with ROS 2 Jazzy and
Python in Ubuntu WSL and the existing Webots R2025a installation on Windows.
Connection and bounded cleanup are tested; the later robotics pipeline remains unimplemented.

The later mission flow is:
mission assignment → navigation goal → motion command → actuator adapter.
Sensor measurements return through the simulator adapter to estimation/navigation.
Evaluation ground truth follows a separate path to experiment analysis.

## Package responsibilities and introduction points

| Package | Responsibility | First needed |
|---|---|---|
| autonav_simulation | Worlds and simulator adapter; evaluation interfaces later | Introduced in 1.2 |
| autonav_description | Robot geometry, dimensions, joints, sensor mounting and fixed frames | 1.3 robot model |
| autonav_bringup | Compose launch processes and configuration | Introduced in 1.2 |
| autonav_control | Reusable kinematics and motion control | Phase 2, or earlier only with a reviewed need |

Later packages may cover localization, mapping, navigation, mission execution,
simulated safety, diagnostics and evaluation. Their boundaries will be reviewed
against actual functionality. Custom interfaces wait for a concrete requirement.

## Current clock and future robotics contracts

| Interface | Message / rule | Intended owner |
|---|---|---|
| /cmd_vel | geometry_msgs/msg/Twist; linear.x in m/s, angular.z in rad/s | One active command source initially |
| /clock | rosgraph_msgs/msg/Clock; simulated time | Upstream Ros2Supervisor; single publisher verified in 1.2 |
| /joint_states | sensor_msgs/msg/JointState; measured wheel positions | Simulator adapter when encoders are integrated |
| /scan | sensor_msgs/msg/LaserScan | Simulator adapter when LiDAR is integrated |
| Ground truth | Separate evaluation interface; exact topic/type deferred | Simulator-only evaluator |
| Fixed robot transforms | /tf_static, and joint-dependent /tf as applicable | robot_state_publisher |

Command consumers will need a small queue, an explicit freshness policy and
zero motor commands after a timeout. Initial sensor QoS will be chosen against
publisher/subscriber compatibility, rather than copied blindly from examples.

## Coordinates and future transform ownership

Use SI units. The intended robot convention is x forward, y left and z up;
positive yaw is counterclockwise viewed from above. Verify Webots device axes
and world-to-ROS conversion against this convention before accepting motion.

The future localization chain is:
map → odom → base_link → sensor frames.

Only one selected localization mode supplies map → odom: SLAM during mapping,
or AMCL for known-map operation. One selected odometry/estimator authority
supplies odom → base_link. Robot geometry supplies the sensor transforms.
Phase 1 does not require a fabricated map transform.

## Failures to resolve incrementally

Bridge connection loss, reversed wheel axes, wrong dimensions, stale commands,
duplicate TF authorities, inconsistent timestamps and reset/shutdown behaviour.
Keep simulator APIs in the adapter so future hardware drivers can replace it.
