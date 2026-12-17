# AutoNav — Autonomous Warehouse Mobile Robot

A learning-first robotics engineering project by Adeel Nasir, built around
ROS 2 Jazzy, Python and Webots.

## Current status

Milestone 1.1: repository foundation tested and validated (repository checks only).
Learner review is pending. No AutoNav ROS packages or robot behaviour exist yet.

The environment audit verified ROS communication in Ubuntu WSL. It did not
validate AutoNav simulation, localization, navigation or mission execution.

## Agreed first scenario

One Pioneer 3-DX transports a simulated tote between pickup and delivery stations
in a small warehouse. Pickup and delivery will use logical acknowledgements.
The proposed initial world is approximately 12 × 8 m with two shelf rows,
clear aisles and static obstacles. Exact geometry remains to be reviewed.

The first deliverable is reproducible commanded motion in simulation.
Autonomous pickup-to-delivery missions are a later deliverable.

## Workspace

The canonical Git checkout and colcon workspace are
`/home/adeel/autonav_ws` in the `Ubuntu-24.04` WSL distribution.

Run development commands inside that distribution:

```bash
cd /home/adeel/autonav_ws
source /opt/ros/jazzy/setup.bash
git status --short --branch
colcon list --base-paths src
```

At milestone 1.1, the package list should be empty. There is nothing to build
or launch yet. Do not source the earlier RoboNav workspace overlays here.

## Repository layout

- `src/`: future ROS packages, introduced only when needed.
- `docs/`: design, decisions, learning, validation and experiment records.
- `AGENTS.md`: collaboration and engineering rules for coding assistants.

Build, install, log and local recording directories are ignored by Git.

## Project records

- [Environment audit](docs/ENVIRONMENT.md)
- [Architecture and interface proposal](docs/ARCHITECTURE.md)
- [Roadmap and milestone gates](docs/ROADMAP.md)
- [Engineering decisions](docs/DECISIONS.md)
- [Learning log and your first exercise](docs/LEARNING_LOG.md)
- [Testing and verified results](docs/TESTING.md)
- [Experiment protocol and planned measurements](docs/EXPERIMENTS.md)

## Next review

Complete the milestone 1.1 exercise in the learning log and review the current
structure together before starting milestone 1.2, the ROS–Webots integration proof.
