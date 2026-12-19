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

**Learning review at the foundation handoff:** pending. Adeel subsequently
explicitly authorized 1.2; exercise answers remain unrecorded.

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

RViz rendering, robot movement, sensor timing, TF correctness, motion-command
timeout behaviour, localization, navigation and missions remain untested.
The later section records stationary Webots connectivity and lifecycle checks.

## Milestone 1.2 — verified 2026-12-19

[Machine-readable evidence](results/milestone_1_2.json) preserves all six
live attempts, stopped-fixture rejection and source-file digests. Raw logs remain
in the ignored local log/milestone_1_2 directory.

| Check | Actual result |
|---|---|
| colcon build --symlink-install --packages-up-to autonav_bringup | Two packages built; exit 0 |
| colcon test --packages-select autonav_simulation | Eight tests passed |
| colcon test-result --verbose | 8 tests, 0 errors, 0 failures, 0 skipped |
| Configured flake8 on authored Python | Exit 0 |
| Installed launch --show-args | Host, port, GUI and mode arguments exposed |
| Final run 5, GUI disabled | Three heartbeats, 65 clock samples; check exit 0 |
| Final run 6, GUI enabled | Three heartbeats, 65 clock samples; check exit 0 |
| Final publisher ownership | One Ros2Supervisor clock; one autonav_bridge_probe heartbeat |
| Final shutdowns | Launch exited 0; no active fixture driver remained |
| Stopped-fixture check --timeout 1 | No heartbeat/clock data; expected exit 1 |

The eight tests include seven network configuration cases and a real subprocess
regression that recreates an upstream wrapper exiting before a signal-resistant
descendant. The latter verifies that the descendant stops executing.

Both final live runs observed heartbeat stamps 0.032, 1.056 and 2.080 s, and
step counts 1, 33 and 65. These are sample counts/progress checks, not packet-loss,
latency or throughput measurements. Domain 183 and port 1235 isolated the final
checks. Existing Windows Webots on port 1234 was not stopped by the fixture.

### Failures and corrections retained

- The first colcon test run discovered no tests. Declaring pytest in package test
  metadata corrected discovery; zero collected tests was not treated as success.
- Live runs 1 and 2 stalled downloading remote assets. The second run's UI
  showed Downloading assets at 0%. Local unchanged R2025a resources fixed startup.
- Run 3 passed the connection check, but its driver did not shut down with its
  wrapper. A closed TCP port alone was insufficient cleanup evidence.
- Run 4 received progressing data but found two heartbeat publishers, so it
  correctly failed. Disabling Python signal installation alone was insufficient.
- The two identified earlier fixture drivers were stopped after checking their
  executable, configuration path, domain and controller URL. No unrelated
  process was selected. The managed controller and regression test then fixed
  containment; runs 5 and 6 confirmed it.

### Known shutdown limitation

The upstream C++ driver still required SIGKILL within its owned process group.
The manager first forwards SIGINT, then bounds TERM/KILL cleanup. This is logged
explicitly. Windows Webots reported exit code 1 and the Python supervisor -2 when
interrupted. The launch manager returned 0 and the owned driver set was empty.

This validates containment and repeatable relaunch, not graceful upstream driver
disconnection. Graceful disconnection remains open. There is no motion-control
or physical robot safety claim.

### Reproduce package checks

Run from the root of the Ubuntu workspace:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to autonav_bringup
source install/local_setup.bash
colcon test --packages-select autonav_simulation --event-handlers console_direct+
colcon test-result --verbose
python3 -m flake8 src/autonav_simulation/autonav_simulation src/autonav_simulation/test src/autonav_simulation/setup.py src/autonav_bringup/launch
```

The root .flake8 sets a 99-character line limit, double quotes and Google import
grouping for the already-installed plugins. Live commands and learner exercises
are in [the milestone guide](MILESTONE_1_2.md).

## Viewport correction — 2026-12-19

Adeel's checker passed while Webots displayed only the background. The original
world placed the camera at (0, 0, 4) but omitted a downward orientation.
That camera mistake was not covered by the original ROS-only health check.

The world now explicitly rotates the viewpoint 90 degrees about +Y and uses a
60-degree field of view. A separate GUI fixture on port 1236 / ROS domain 184
visually showed the Pioneer and floor. Its checker passed with three heartbeats,
52 clock samples and one publisher per topic. The verification launch was then
stopped with no active driver remaining in its domain; Adeel's running fixture
was left untouched. [Viewport verification evidence](results/viewport_fix.json)

A running launch uses a temporary world copy. After this source correction,
stop the launch with Ctrl+C and start it again to load the fixed camera.
The fixture is intentionally stationary and runs until stopped; the bounded
checker exits after success. This is still milestone 1.2.
