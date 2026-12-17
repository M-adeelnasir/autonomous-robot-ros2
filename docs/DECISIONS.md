# Engineering decisions

All entries below were agreed on 2026-12-17. Agreement on a direction does not
mean its implementation has been validated.

## D001 — WSL-native canonical workspace

**Accepted.** Use /home/adeel/autonav_ws in Ubuntu-24.04 as the single checkout
and colcon workspace. Keep ROS tooling and Python in Ubuntu. Avoid duplicate
working copies and accidental sourcing of older RoboNav overlays.

Rationale: Linux-side storage suits Linux build tools and avoids cross-filesystem
build overhead. The earlier Windows AutoNav folder contained no project files.
It now holds routing documentation only. The desktop attachment tool rejected
the WSL UNC path, so no automatic checkout attachment was created.
[Microsoft filesystem guidance](https://learn.microsoft.com/en-us/windows/wsl/filesystems)

## D002 — Initial robot and simulator arrangement

**Accepted direction; integration pending.** Start with Pioneer 3-DX and the
existing Windows Webots R2025a installation. Use ROS 2 Jazzy in WSL.

Rationale: build on Adeel's robot experience and reviewed algorithms. The
webots_ros2 2025.0.0 release targets R2025a; the local cached Ubuntu index offers
that driver version. Verify the actual installed bridge and connection in 1.2.
[Upstream release](https://github.com/cyberbotics/webots_ros2/releases/tag/2025.0.0)

## D003 — First warehouse use case

**Accepted.** One robot transports a simulated tote between fixed pickup and
delivery stations. Start with static obstacles and logical handover confirmation.
Manipulation, fleet operation and physical deployment remain future work.

## D004 — Incremental packages and learner review

**Accepted.** Milestone 1.1 creates no ROS packages and installs no dependencies.
Introduce simulation, description and bringup packages as their functions become
necessary. Keep reusable algorithms independent of Webots and preserve a separate
ground-truth evaluation path. Review each milestone with Adeel before advancing.

## Open choices

Exact warehouse layout, robot dimensions, device configuration, bridge launch
details, command freshness implementation and QoS values remain to be verified
or decided in their implementation milestones.
