# Testing and verified results

## Evidence rules

Report the scope actually checked. A successful ROS demo is not evidence that
AutoNav navigation works. An empty package list is expected at milestone 1.1
and is not a successful robot build.

## Environment baseline — 2026-12-17

The initial audit sourced /opt/ros/jazzy/setup.bash in Ubuntu-24.04 and verified
that Python 3.12.3 could import rclpy.

An isolated six-second communication check used the installed executables:

- C++ publisher: /opt/ros/jazzy/lib/demo_nodes_cpp/talker
- Python subscriber: /opt/ros/jazzy/lib/demo_nodes_py/listener
- ROS_DOMAIN_ID=181 and ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
- Temporary ROS logs, removed after both processes stopped

**Observed:** rmw_fastrtps_cpp; five published messages; four received after
discovery; both processes exited with code 0 after SIGINT.

**Scope:** basic local ROS communication only. Not a delivery-rate benchmark,
cross-host networking test or simulation integration test.

## Milestone 1.1 checks

Repository checks run on 2026-12-17 using a one-off Python standard-library
checker and the installed Git/colcon commands. No test framework was installed.

| Check | Observed result |
|---|---|
| Required foundation files | 12 present |
| Text encoding and whitespace | UTF-8, LF, final newlines and no trailing whitespace |
| Internal Markdown links | 7 resolve within the repository |
| Git branch / remote | main / no remote |
| Ignore policy | 9 generated paths ignored; 6 source/document examples retained |
| colcon list --base-paths src | Exit 0; zero packages, as expected |
| git diff --cached --check | Exit 0; no whitespace errors |

The ignore probes covered build/install/log output, a virtual environment,
Python/tool caches and recordings, plus source, configuration and documentation
paths that must remain visible.

The baseline is committed locally after these checks. Use git log -1 --oneline
and git status --short --branch to inspect the revision and checkout state;
the handoff records the actual final result without embedding a self-referential
current commit hash in tracked files.

**Learning review:** pending. Repository checks do not establish Adeel's
understanding or authorize the next milestone.

## Reproduce the basic repository inspection

Run inside Ubuntu-24.04:

```bash
cd /home/adeel/autonav_ws
git status --short --branch
git log -1 --oneline
git diff --check
git ls-files
source /opt/ros/jazzy/setup.bash
colcon list --base-paths src
```

Do not use bash nounset mode when sourcing the ROS setup scripts; these scripts
may reference optional unset environment variables.

## Not tested

Webots controller connectivity, RViz rendering, robot movement, sensor timing,
TF correctness, command timeout behaviour, localization, navigation and missions.
No AutoNav unit or integration tests exist because no runtime component exists.
