# Milestone 1.2 — ROS–Webots integration proof

## Objective and boundary

Launch the installed Windows Webots R2025a from ROS 2 Jazzy in WSL, connect
external controllers to a stationary Pioneer and verify live simulation time.
No velocity command subscription or motor-control algorithm is implemented.

The world is a 4 × 4 m integration fixture, not the Phase 1.4 warehouse.
The minimal URDF configures the bridge plugin; it is not the physical robot
description planned for milestone 1.3. The R2025a robot assets and textures are
packaged locally with source URLs and checksums; runtime asset download is unnecessary.

## Theory and data flow

Webots owns physics and the basic 32 ms simulation timestep. The Pioneer's
controller field is <extern>, so Webots waits for an external controller.
The controller name, port and host must match the intended simulation instance.

The upstream bridge driver loads BridgeProbe and calls step() after each
simulation step. The plugin does not call robot.step() itself. A separate
upstream Ros2Supervisor controller publishes /clock from Webots simulation time.
There is exactly one intended /clock authority in this fixture.

A heartbeat proves that the Pioneer controller is connected and stepping.
It does not prove that motion, sensors, odometry or navigation are correct.
A paused simulator should stop advancing its clock and producing step-driven
heartbeats even while the operating system and ROS graph remain alive.

| Component | Input | Output / responsibility |
|---|---|---|
| autonav_bringup launch | Host, port, GUI and mode arguments | Starts and composes the processes |
| Windows Webots | Pinned world and external connections | Physics and simulation stepping |
| Upstream bridge driver | Pioneer connection and plugin config | Calls the Python probe at each step |
| Managed controller wrapper | Upstream command | Contains and cleans up its owned process group |
| BridgeProbe ROS node | Robot identity and simulator time | /autonav/simulation/heartbeat |
| Upstream Ros2Supervisor | Supervisor connection | Sole /clock publisher |
| check_bridge | Live heartbeat and clock topics | Bounded JSON report and process exit status |

The heartbeat uses diagnostic_msgs/msg/DiagnosticArray, reliable delivery,
depth 1 and volatile durability. Its stamp is obtained directly from Webots
simulation time. The probe node enables use_sim_time. The upstream supervisor's
timer intentionally uses wall time so it can drive simulation and publish /clock.

The checker accepts best-effort clock delivery (compatible with the supervisor's
reliable publisher), requires progress and checks publisher ownership. Its timeout
uses monotonic wall time so a missing or paused simulation cannot block it forever.

## Dependency and networking decisions

Install only ros-jazzy-webots-ros2-driver and required dependencies. Version
2025.0.0 targets R2025a. The package manifest records this upstream version;
the exact installed Debian versions are recorded in the testing evidence.

On this WSL system the DNS resolver is a tunnel address, not the Windows gateway.
The upstream helper uses that resolver address. AutoNav instead calls the same
controller executable with an explicit host and configures the supervisor URL.
The default host is discovered from the WSL IPv4 default route. Mirrored/VPN/custom
network configurations can use controller_host:=<Windows IPv4>. No installed
ROS source, DNS, firewall or global WSL settings are modified.

Port 1235 separates this fixture from the existing Webots session on 1234.
Select another unused port if necessary. Only one AutoNav fixture should run in
a given ROS domain because /clock and the heartbeat have fixed topic names.

## Build and run — Ubuntu-24.04 terminal

From the repository root:

```bash
cd /home/adeel/autonav_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to autonav_bringup
source install/local_setup.bash
ros2 launch autonav_bringup bridge_probe.launch.py
```

In a second Ubuntu terminal:

```bash
cd /home/adeel/autonav_ws
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
ros2 run autonav_simulation check_bridge --timeout 30
```

The check requires at least three progressing heartbeats, ten progressing clock
samples and one expected publisher per topic. Success exits 0; timeout or a
failed contract exits 1. A failure is an integration finding, not a reason to
increase the timeout indefinitely.

Use Ctrl+C in the launch terminal to stop the fixture. The launch requests a
full shutdown if any of its three processes exits. The manager contains the
upstream controller's descendants in its own process group and performs bounded
cleanup if the upstream driver does not exit. Forced SIGKILL was required in the
verified runs and is logged explicitly. Windows Webots may report exit code 1
and the Python supervisor -2 when interrupted. Do not treat this as a verified
graceful disconnect; the verified guarantee is no active owned driver afterward.

Do not reset a running world in place during this milestone; stop and relaunch
the full fixture instead. Do not use global process-name kill commands.

## What should appear on screen

The Pioneer should be visible on a grey floor from above. It remains stationary:
this milestone implements connection diagnostics, not motor commands.
The launch continues until Ctrl+C; check_bridge exits after collecting evidence.

A successful heartbeat does not validate camera framing. If using a world
launched before the camera correction, stop the entire launch and start it
again. Reloading its old temporary world alone will not load changed source.

## Your practical task and review

1. Launch the fixture and inspect its heartbeat and /clock.
2. Pause Webots. Predict the checker result, run it with --timeout 5, and
   explain why ROS nodes may still appear in the graph despite the failure.
3. Resume and rerun the checker. Identify which file chooses the controller
   connection and which file creates the heartbeat.
4. Explain why this proof is insufficient evidence for correct robot movement.

Record your observations in LEARNING_LOG.md. Codex handles launch/package
boilerplate and connectivity diagnosis; Adeel owns prediction and analysis.

## Verification status

Build, eight tests, lint, two fresh live launches and stopped-fixture rejection
are verified. Bounded cleanup leaves no active fixture driver; graceful upstream
disconnection remains unresolved. See TESTING.md for actual evidence and failed
attempts. Learner review is pending; stop before milestone 1.3.

## Authoritative references

- [Pinned bridge launcher](https://raw.githubusercontent.com/cyberbotics/webots_ros2/2025.0.0/webots_ros2_driver/webots_ros2_driver/webots_launcher.py)
- [Pinned controller launcher](https://raw.githubusercontent.com/cyberbotics/webots_ros2/2025.0.0/webots_ros2_driver/webots_ros2_driver/webots_controller.py)
- [External controller documentation](https://cyberbotics.com/doc/guide/running-extern-robot-controllers?version=R2025a)
