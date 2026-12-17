# Architecture

## Implemented now

Git repository, documentation and an empty colcon source directory.
There are no AutoNav nodes, topics, services, actions or packages yet.

## Agreed direction

One differential-drive Pioneer 3-DX in a Webots warehouse, with ROS 2 Jazzy and
Python in Ubuntu WSL and the existing Webots R2025a installation on Windows.
This is the selected baseline; end-to-end integration remains untested.

The later mission flow is:
mission assignment → navigation goal → motion command → actuator adapter.
Sensor measurements return through the simulator adapter to estimation/navigation.
Evaluation ground truth follows a separate path to experiment analysis.

## Packages to introduce when needed

| Package | Responsibility | First needed |
|---|---|---|
| autonav_simulation | Worlds, simulator adapter, device access and evaluation ground truth | 1.2 integration proof |
| autonav_description | Robot geometry, dimensions, joints, sensor mounting and fixed frames | 1.3 robot model |
| autonav_bringup | Compose launch processes and configuration | 1.2 as launch composition is needed |
| autonav_control | Reusable kinematics and motion control | Phase 2, or earlier only with a reviewed need |

Later packages may cover localization, mapping, navigation, mission execution,
simulated safety, diagnostics and evaluation. Their boundaries will be reviewed
against actual functionality. Custom interfaces wait for a concrete requirement.

## Proposed initial contracts, not implemented interfaces

| Interface | Message / rule | Intended owner |
|---|---|---|
| /cmd_vel | geometry_msgs/msg/Twist; linear.x in m/s, angular.z in rad/s | One active command source initially |
| /clock | rosgraph_msgs/msg/Clock; simulated time | Exactly one bridge/supervisor source, to verify in 1.2 |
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
