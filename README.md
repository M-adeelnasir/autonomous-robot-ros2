# AutoNav: autonomous warehouse robot

A simulated warehouse robot, built step by step with **ROS 2 Jazzy**, **Webots** and
**Python**. The goal is a robot that maps a warehouse, finds its own position, plans
paths and carries totes between a pickup and a delivery station.

The core algorithms (wheel odometry, heading fusion and occupancy-grid mapping) are
written in plain Python, separate from ROS and Webots, so they are easy to read and test.

## What works today

- **Driving:** follows `/cmd_vel` speed requests, with speed limits and a command timeout
- **Obstacle stop:** a filtered sonar and the LiDAR stop the robot before an obstacle
- **Obstacle avoidance:** plans a new path when something not on the map blocks the way
- **Wheel odometry:** position and heading from the wheel encoders
- **Sensor fusion:** combines the wheels and a gyro, and ignores the wheels when they slip
- **LiDAR mapping:** builds an occupancy grid from 360-beam scans
- **Saved maps:** a ROS service writes the map as standard `.pgm` and `.yaml` files
- **RViz:** shows the robot, LiDAR scan, coordinate frames and live map

**Planned next:** localization on a saved map, path planning, and delivery missions.
The [roadmap](docs/ROADMAP.md) lists the full plan and the known limitations.

## Measured results

Each result comes from one simulated run, compared with the warehouse model.

| What was measured | Result |
|---|---|
| Heading error after a 536° turn, wheels only | 1.19° |
| Heading error after the same turn, wheels and gyro | 0.03° |
| Occupied map cells within 5 cm of a real wall or shelf | 806 of 811 |
| Median LiDAR beam error after a 37° turn | 1.7 cm |

The simulated gyro has a constant bias, so a real robot would do worse.

## How it fits together

```text
Webots robot <--> robot_controller --> /scan, /imu/data, /odom
                                             |
                      fused_odometry <-------+  (wheels + gyro)
                             |               |
                       robot position        |
                             |               |
                             +--> mapper <---+  (LiDAR)
                                    |
                                  /map --> RViz and saved map files
```

| Folder in `src/autonav_simulation` | What it holds |
|---|---|
| [`controllers/robot_controller`](src/autonav_simulation/controllers/robot_controller/README.md) | Drives the robot and publishes its sensors |
| `estimation` | Gyro heading, wheel and gyro fusion |
| [`mapping`](src/autonav_simulation/mapping/README.md) | Occupancy grid, mapper and map files |
| `launch`, `rviz`, `urdf` | Startup, RViz view and robot description |
| `worlds`, `protos` | Webots warehouse and Pioneer 3-DX model |

## Run it

The project is developed with Webots R2025a on Windows and ROS 2 Jazzy on Ubuntu 24.04
in WSL2. It also needs the `webots_ros2_driver` package.

```bash
git clone https://github.com/M-adeelnasir/autonav-amr.git ~/autonav_ws
cd ~/autonav_ws
./autonav build
```

Open `src/autonav_simulation/worlds/warehouse.wbt` in Webots and press **Real-time**. Then:

```bash
./autonav robot        # Terminal 1: robot, sensor fusion and RViz
./autonav mapper       # Terminal 2: start building a map
./autonav forward 10   # Terminal 3: drive forward for 10 seconds
./autonav save-map     # Terminal 3: save the map
```

The [command guide](docs/COMMANDS.md) explains when to use each command and what to do
if something goes wrong.

## More to read

- [Roadmap, evidence and limitations](docs/ROADMAP.md)
- [Learning log](docs/LEARNING_LOG.md)
- [How the mapping algorithm works](src/autonav_simulation/mapping/README.md)

## Credits

The Pioneer 3-DX model and textures come from
[Webots](https://github.com/cyberbotics/webots) by Cyberbotics Ltd. and are licensed for
use only with Webots. See their [source list](src/autonav_simulation/protos/pioneer3/README.md).

Created by [Adeel Nasir](https://github.com/M-adeelnasir).
