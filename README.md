# AutoNav — Autonomous Warehouse Mobile Robot

A learning-first robotics engineering project by Adeel Nasir, built around
ROS 2 Jazzy, Python and Webots.

## Current status

Milestones 1.1 and 1.2 have repository and integration evidence recorded.
The stationary Pioneer controller connects to Windows Webots from ROS in WSL,
publishes a progressing heartbeat, and uses the upstream supervisor's /clock.
Two final live launches passed on 2026-12-19, including a GUI-enabled launch.

Shutdown containment is verified, but the upstream controller still requires
forced process-group cleanup. Graceful disconnection is an open limitation.
Learner review is pending. Robot motion, sensor integration, localization,
navigation and mission execution have not been implemented or validated.

## Agreed first scenario

The eventual first mission transports a simulated tote between pickup and
delivery stations in a small warehouse, using logical handover acknowledgements.
The proposed warehouse is approximately 12 × 8 m with two shelf rows,
clear aisles and static obstacles. Exact geometry remains to be reviewed.

The current 4 × 4 m integration fixture establishes connectivity only.
Commanded motion and the warehouse belong to later Phase 1 milestones.

## Workspace and launch

The canonical Git checkout and colcon workspace are
`/home/adeel/autonav_ws` in the `Ubuntu-24.04` WSL distribution.

Run inside an Ubuntu terminal:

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

Stop the launch with Ctrl+C. Read the
[milestone guide](docs/MILESTONE_1_2.md) for interfaces, network configuration,
scope, shutdown behaviour and your practical exercise.
Do not source the earlier RoboNav workspace overlays here.

## Repository layout

- `src/autonav_simulation/`: stationary world, pinned Pioneer assets, probe,
  controller containment, live checker and focused tests.
- `src/autonav_bringup/`: launch composition.
- `docs/`: design, decisions, learning, validation and experiment records.
- `AGENTS.md`: collaboration and engineering rules.

Build, install, log and local recording directories are ignored by Git.
No Git remote or remote publication has been configured.

## Project records

- [Environment audit](docs/ENVIRONMENT.md)
- [Architecture and interface contracts](docs/ARCHITECTURE.md)
- [Roadmap and milestone gates](docs/ROADMAP.md)
- [Engineering decisions](docs/DECISIONS.md)
- [Learning log and exercises](docs/LEARNING_LOG.md)
- [Testing and verified results](docs/TESTING.md)
- [Experiment protocol and observations](docs/EXPERIMENTS.md)

## Next review

Complete the milestone 1.2 observations in the learning log. Review the
integration boundary and known shutdown limitation together before milestone 1.3.
