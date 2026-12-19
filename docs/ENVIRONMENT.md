# Environment audit

Observed on 2026-12-17 (Europe/Berlin). This is an inventory snapshot, not an
installation script or a claim that simulator integration works.

## Verified baseline

| Item | Observed |
|---|---|
| Host | Windows 11 Pro, build 26300; Dell Precision 3480 |
| CPU | Intel Core i5-1350P, 12 cores / 16 logical processors |
| RAM | 31.7 GiB physical; approximately 15 GiB visible in WSL |
| GPU | Intel Iris Xe integrated graphics |
| Backing storage | Approximately 145 GiB free on C: at initial audit |
| WSL | 2.6.3.0; Ubuntu-24.04 uses WSL2 |
| Ubuntu | Reports 24.04.5 LTS; kernel 6.6.87.2-microsoft-standard-WSL2 |
| Python | Ubuntu Python 3.12.3 |
| ROS | Jazzy desktop; rclpy 7.1.13; Fast DDS RMW verified at runtime |
| Webots | Windows resources/version.txt reports R2025a |
| Git | Ubuntu 2.43.0; Windows 2.53.0 |
| Build tools | colcon, rosdep, CMake, GCC/G++ and Make present |
| Scientific Python | NumPy 1.26.4; SciPy 1.11.4; Matplotlib 3.6.3 |
| Tests | pytest 7.4.4 available |
| Editor | code resolves to Cursor; standalone VS Code not verified |
| Docker | Windows CLI 29.2.0 and Compose 5.0.2; engine not tested |

WSLg display variables and /dev/dxg are present. Rendering performance has not
been measured. WSL's large virtual filesystem capacity must not be interpreted
as free physical storage on the Windows backing drive.

## Initial missing-package findings (before milestone 1.2)

| Dependency | Audit finding | Plan |
|---|---|---|
| webots_ros2_driver | Not installed; cached apt candidate 2025.0.0 | Introduce in milestone 1.2 |
| xacro | Not installed; cached apt candidate 2.1.1 | Introduce with parameterized description |
| joint_state_publisher | Not installed | Only if a concrete use requires it |
| Nav2, SLAM Toolbox, robot_localization | Not installed | Defer to corresponding phases |
| Ruff | Not installed for system Python | Optional later tooling decision |

Cached apt candidates were inspected without apt update. Confirm availability
and dependencies again when installation becomes necessary.

## Existing work inspected

- /home/adeel/robonav_ws: four ROS packages; Git main; untracked mapping work preserved.
- /home/adeel/ros2_ws: four earlier ROS packages, including duplicate RoboNav names.
- Windows Desktop/Robotics/PioneerNav: kinematics, odometry, sensor processing,
  estimation, mapping, planning and Webots controller examples.
- Windows Desktop/Robotics/WebotsLab: an R2025a training world.
- Windows Desktop/Robotics/safeNav: Bayes filter code and pinned requirements.

PioneerNav's world mixes an R2025a header with R2022b PROTO references and selects
proxy_controller, while its local controllers directory contains pioneer_controller.
Some test-named scripts are demonstrations with top-level assertions/plotting.
Review and test reusable code selectively; do not copy it wholesale.

## Known limits and sources

The Webots command-line version probe did not return usable output and was
interrupted. R2025a is verified from installed metadata, not a successful
simulator startup test. No dependencies were installed during the audit.

Ubuntu Noble is the documented Jazzy binary-package base:
[official Jazzy installation source](https://raw.githubusercontent.com/ros2/ros2_documentation/jazzy/source/Installation/Ubuntu-Install-Debs.rst).

The bridge's 2025.0.0 release targets Webots R2025a:
[Cyberbotics release](https://github.com/cyberbotics/webots_ros2/releases/tag/2025.0.0).
The release launcher includes WSL handling for the Windows executable:
[launcher source](https://raw.githubusercontent.com/cyberbotics/webots_ros2/2025.0.0/webots_ros2_driver/webots_ros2_driver/webots_launcher.py).

## Milestone 1.2 changes — confirmed 2026-12-19

Six packages were installed, with no package upgrades/removals:

| Package | Installed Debian version |
|---|---|
| ros-jazzy-webots-ros2-driver | 2025.0.0-1noble.20261105.110254 |
| ros-jazzy-webots-ros2-importer | 2025.0.0-1noble.20261104.172312 |
| ros-jazzy-webots-ros2-msgs | 2025.0.0-1noble.20261105.062130 |
| ros-jazzy-xacro | 2.1.1-1noble.20261025.230251 |
| ros-jazzy-vision-msgs | 4.1.1-3noble.20261105.061031 |
| python3-collada | 0.7.2-1 |

Xacro arrived as a required bridge dependency. No Nav2, SLAM Toolbox or estimator
was introduced. Existing flake8 tooling was used without installing a new linter.

Live Windows Webots startup/controller connections are now verified for the
integration fixture, superseding the initial audit's startup limitation.
Rendering performance, navigation and physical robot operation remain unmeasured.
