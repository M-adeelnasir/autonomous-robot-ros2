# AutoNav — Autonomous Warehouse Mobile Robot

A learning-first robotics project by Adeel Nasir.

## Current state

The generated ROS integration was intentionally removed at Adeel's request.
The Pioneer robot model, textures, floor, lighting and corrected camera remain.
There are currently no AutoNav ROS packages, launch files, bridge plugins,
heartbeat/checker programs or process-manager programs in the working tree.

Adeel will implement the connection himself, following one explained step at a
time. The assistant provides instructions and review unless explicitly asked
to perform a particular action.

## Retained simulation

Open this file directly in Windows Webots using File > Open World:

```text
\\wsl.localhost\Ubuntu-24.04\home\adeel\autonav_ws\src\autonav_simulation\worlds\pioneer_base.wbt
```

The same source file inside Ubuntu is:

```text
/home/adeel/autonav_ws/src/autonav_simulation/worlds/pioneer_base.wbt
```

The Pioneer has controller "<none>", so it does not wait for a ROS connection.
The robot is expected to remain stationary. Its local models and textures are
stored beside the worlds directory under protos/pioneer3.

The directory name autonav_simulation currently groups simulator assets only;
it is not a ROS package because its package.xml and packaging code were removed.
The ROS and Webots system installations remain available for future manual work.

## Learning workflow

1. Explain the objective, concepts, files and expected result.
2. Give Adeel one small implementation or inspection step.
3. Adeel performs it and shares the result.
4. Review the result and explain important details before the next step.

Start by opening the retained world and identifying the Pioneer, floor and camera.
Do not start ROS integration until Adeel is ready.

## Records and recovery

- [Current architecture](docs/ARCHITECTURE.md)
- [Roadmap](docs/ROADMAP.md)
- [Learning log](docs/LEARNING_LOG.md)
- [Decisions](docs/DECISIONS.md)
- [Verification](docs/TESTING.md)
- [Environment](docs/ENVIRONMENT.md)
- [Experiments](docs/EXPERIMENTS.md)

Earlier generated integration code and test evidence remain recoverable in Git
history at commits d46b504 and 067a48c. They are not current functionality.
The original Windows Desktop/AutoNav folder contains routing documentation only.
