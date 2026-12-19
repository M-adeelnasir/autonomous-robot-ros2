# Engineering decisions

D001–D004 record the direction agreed on 2026-12-17. Later entries record
implementation choices within authorized milestones and their validation limits.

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

**Accepted; connection validated in milestone 1.2.** Start with Pioneer 3-DX and the
existing Windows Webots R2025a installation. Use ROS 2 Jazzy in WSL.

Rationale: build on Adeel's robot experience and reviewed algorithms. The
webots_ros2 2025.0.0 release targets R2025a; the local cached Ubuntu index offers
that driver version. It is now installed and live-tested; see TESTING.md.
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

Exact warehouse layout, robot dimensions, sensor configuration, motion-command
freshness and later interface QoS remain open. Graceful upstream controller
disconnection also remains unresolved; scoped forced cleanup is verified.

## D005 — Explicit Windows endpoint (implemented in 1.2)

The installed bridge 2025.0.0 reads the DNS resolver as the WSL host address.
This system uses DNS tunneling, so the resolver is not the Windows gateway.
Call the same upstream controller executable with an explicit TCP host/port,
and pass the matching supervisor URL. Auto selects the WSL IPv4 default gateway;
controller_host provides an override. Do not patch installed ROS files or DNS.

## D006 — Pinned local Pioneer resources (implemented in 1.2)

Two remote-asset launches stalled at Webots' Downloading assets stage.
Package the same unmodified R2025a Pioneer PROTOs and referenced textures locally.
Twenty upstream resources total 1,791,060 bytes. Preserve original notices,
and record each source URL, byte size and SHA-256 digest in SOURCES.json.
No robot platform substitution or geometry change was made.

## D007 — Contain upstream controller descendants (validated 2026-12-19)

Stopping the upstream wrapper could leave its C++ driver running. A subsequent
live check found two heartbeat publishers and correctly failed. Disabling Python
signal installation alone did not resolve the upstream lifecycle behaviour.

A small manager starts only the upstream controller in a new process group.
On shutdown or wrapper exit it bounds cleanup and terminates remaining members
of that owned group. A real subprocess regression test reproduces a wrapper
exiting before a signal-resistant descendant. Two live launches verified no
active AutoNav driver remained. Forced SIGKILL was observed and is reported;
this is containment, not proof of graceful controller disconnection.
