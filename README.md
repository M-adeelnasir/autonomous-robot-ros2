# Autonomous warehouse robot with ROS 2

A simulated warehouse robot that maps a room with its LiDAR (SLAM), finds its own position,
plans safe paths, drives around new obstacles and carries out a delivery mission.
Built with **ROS 2 Jazzy**, **Webots** and **Python**.

The SLAM, localization, planning and path-following algorithms, including an extended
Kalman filter and a particle filter, are written from scratch in Python. They are separate
from ROS and Webots, so each one can be read and tested on its own.

![The simulated distribution centre in Webots](docs/images/distribution-center.jpg)

*The distribution centre in Webots: storage racks, a packing area, a conveyor and a
loading door. The robot starts at home, next to its charger. The red box, parked outside
the hall, is for obstacle tests.*

## What it can do

| Capability | How it works |
|---|---|
| Mapping | Builds an occupancy grid from 360-beam LiDAR scans |
| SLAM | Recognises places where it was before, and repairs the drift in the whole map |
| Localization | Matches each LiDAR scan with the saved map to correct the odometry |
| Finding a lost robot | A particle filter tests 10,000 guesses against the LiDAR until they agree on one place |
| Recovering from being moved | Notices within seconds that the LiDAR no longer fits the map, stops, turns on the spot and finds its new place |
| Sensor fusion | Combines the wheels with a gyro, and ignores the wheels when they slip |
| Path planning | Finds the shortest grid path with A* that keeps 0.40 m from walls |
| Path following | Steers along the path with pure pursuit |
| Obstacle avoidance | Plans a new path when something not on the map blocks the way |
| Delivery missions | Drives to pickup, delivery and home, and stops safely if a drive fails |
| Safety stop | Blocks forward motion when the sonar or LiDAR sees something too close |

## Two simulated worlds

| World | What it is for |
|---|---|
| [`warehouse.wbt`](src/autonav_simulation/worlds/warehouse.wbt) | A simple 6 x 5 m room with two shelves, used for the first tests |
| [`distribution_center.wbt`](src/autonav_simulation/worlds/distribution_center.wbt) | A realistic 8.2 x 6.8 m hall, used to compare the localization methods |

The two ends of the distribution centre look different to the LiDAR, so a lost robot can
find its place. It also has a sensor for the true position, which is used only to score
the methods. Each world has its own saved map.

![The simple warehouse](docs/images/warehouse.png)

*The simple warehouse, with its pickup station (green) and delivery station (blue).*

## How the robot finds itself with LiDAR

Wheel odometry gives a first guess of the position, but its small errors add up. The
LiDAR measures real distances to the walls, and the saved map says where those walls
are. Comparing the two corrects the guess.

![Matching one LiDAR scan with the saved map](docs/images/localization-matching.png)

1. **Measure.** Every beam gives an angle and a distance, so it becomes one dot around
   the robot.
2. **Score a guess.** Place the dots on the map as if the robot stood at the guessed
   pose. The score is the average distance from each dot to its nearest wall.
3. **Search.** Try many poses around the guess, keep the best one, then repeat with
   smaller and smaller steps.

While the robot drives, this runs again and again with new scans. Each scan moves the
answer only 20% of the way, so one bad scan cannot make the robot jump. A scan that does
not fit the map is ignored.

![Position error with and without LiDAR correction](docs/images/localization-tracking.png)

In this simulated 12 m drive the wheels measure 3% too much. On their own they end 33 cm
away from the true position. With the LiDAR correction the error stays below 5 cm.

[More about the localization code](src/autonav_simulation/localization/README.md)

## Finding a robot that is lost

Scan matching needs a rough starting position. The particle filter does not. It spreads
10,000 guesses over the whole map, moves them with the robot, and keeps those from which
the LiDAR scan fits the map.

![The guesses close in on the robot in RViz](docs/images/particle-filter.gif)

*Recorded in RViz while the robot turned on the spot in Webots. Each yellow arrow is one
guess, and 2,000 of them are drawn. The blue arrow is the true position, which the filter
never reads. The robot model waits at the origin, in white, until the filter is sure.*

[More about the filters](src/autonav_simulation/estimation/README.md)

### When somebody moves the robot

If somebody carries the robot away, its wheels do not turn, so odometry notices nothing.
The LiDAR does, because it suddenly sees other walls. The robot therefore uses two
methods: the particle filter **finds** it, and scan matching **follows** it.

```mermaid
flowchart LR
    follow[Follow with scan matching] -- 2 s of scans that do not fit the map --> search[Stop, turn and search the whole map]
    search -- the guesses agree --> check{Does the scan fit there?}
    check -- yes --> follow
    check -- no --> search
```

| Test | Result |
|---|---|
| Moved at 30 different moments of a recorded mission | Found again 30 of 30 times, after 10 s on average and 21 s at most |
| 30% of the LiDAR beams blocked, robot not moved | No false alarm |
| Carried away twice while running live in Webots | Found both times, about 2 cm from the true position |

[How it works, step by step](src/autonav_simulation/localization/README.md#step-5-notice-when-somebody-moved-the-robot)

## Comparing three localization methods

The same recorded drives are replayed through every method and scored against the true
position from Webots. Webots wheels are almost perfect, so these results use wheels with
added errors: distances 3% too long, false turning and random noise.

| Method | 12 m mission, average error | Short drive with turns, average error | Unknown start |
|---|---|---|---|
| Wheels only | 24.2 cm | 2.7 cm | No |
| Wheels and gyro | 8.1 cm | 2.6 cm | No |
| Scan matching | 1.9 cm | 2.4 cm | No |
| Extended Kalman filter | 1.9 cm | 2.2 cm | No |
| Particle filter | 1.8 cm | 2.2 cm | Found in 20 of 20 tries |

With a known start, the three LiDAR methods are equally good within the limits of this
test: all share an offset of about 2 cm between the saved map and the true position. The
particle filter is the only one that can find a lost robot.

### When something goes wrong

The same 12 m mission, now with extra problems. The numbers are average / worst error.

| Problem | Scan matching | Kalman filter | Particle filter |
|---|---|---|---|
| Wheels spin and report twice the distance, 3 x 0.5 m | 2.2 / 7 cm | 1.9 / 4 cm | 2.0 / 8 cm |
| The robot slides and the wheels report nothing, 3 x 0.5 m | 2.3 / 8 cm | 3.3 / 28 cm | 4.8 / 52 cm |
| LiDAR noise of 5 cm | 1.9 / 4 cm | 1.9 / 5 cm | 1.7 / 3 cm |
| LiDAR noise and 30% blocked beams | 3.6 / 11 cm | 2.5 / 9 cm | 1.6 / 4 cm |
| Start wrong by 0.6 m and 30° | 8 of 8 corrected | 8 of 8 | 4 of 8 |
| Start wrong by 1.5 m and 90° | 0 of 8 | 0 of 8 | 0 of 8, but 8 of 8 when it starts as lost |
| Robot carried to another place | 0 of 8 found again | 0 of 8 | 0 of 8 |

Both filters add doubt for every metre the wheels report. When the robot slides and the
wheels report nothing, they add none, so they trust a wrong position for a while. All
methods were correct again by the end of the drive. These are tests on one recorded drive.

The robot itself uses scan matching together with the particle filter, as described
[above](#when-somebody-moves-the-robot). That found the carried robot in 8 of 8 tries, after
6 to 15 seconds.

### Which method to use when

| Situation | Best choice | Why |
|---|---|---|
| The start is known | Scan matching or Kalman filter | Both are about 2 cm off, and one good guess is enough |
| The robot must report how sure it is | Kalman filter | Its covariance matrix gives the doubt as numbers |
| The start is unknown | Particle filter | It needs no starting guess |
| Many LiDAR beams are blocked | Particle filter | It averages many guesses, so a few bad scans matter less |
| The robot is pushed or slides | Scan matching | It always searches around its last position |
| Two places look the same | Particle filter | In theory it keeps both until the LiDAR sees a difference; not tested yet |

## Drawing a map that corrects itself (SLAM)

A map drawn from wheels and gyro bends, because their small errors add up. SLAM keeps the
scans, notices when the robot comes back to a known place, and shares the mistake over the
whole drive.

![The same scans without and with SLAM](docs/images/slam-before-after.png)

*One recorded 12 m drive with worse wheels and no gyro. Left: drawn where the wheels say.
Right: after SLAM.*

| Recorded 12 m drive, wheels with added errors | Average / worst position error | Wall cells in the right place |
|---|---|---|
| Wheels only | 24.0 / 72 cm | 35% |
| Wheels only, with SLAM | 1.3 / 3 cm | 99% |
| Wheels and gyro | 8.3 / 17 cm | 74% |
| Wheels and gyro, with SLAM | 1.3 / 3 cm | 100% |

A wrong loop would destroy the map, so each one must be possible after the distance driven,
fit well, and be confirmed by a second place nearby.

SLAM can only repair what it sees again. In one live run in Webots, with the same wheel
errors, SLAM was measured twice while the robot drove back:

| Robot's distance from its start | Position error | Heading error |
|---|---|---|
| 2.1 m | 7 cm | 3.5° |
| 0.7 m | 1.7 cm | 0.3° |

At 0.7 m, 97% of the wall cells were within 5 cm of a wall on the older saved map. Without
SLAM it was 38%.

[How to run it](docs/COMMANDS.md#build-a-map-that-corrects-itself-slam)

## Driving around new obstacles

![A new path around a box in the aisle, shown in RViz](docs/images/obstacle-avoidance.png)

*A test in RViz. Black is the saved map, red is the live LiDAR scan, pink marks things
that are not on the map, and green is the planned path. A box blocks the aisle, so the
robot goes around the shelf.*

[More about the planner](src/autonav_simulation/planning/README.md)

## Measured results

All results come from simulation. The Webots results are single runs.

| What was measured | Where | Result |
|---|---|---|
| Correcting a start guess that was 36 cm and 15° wrong | Webots | About 4.5 cm and 0.1° from the true pose |
| Full mission: pickup, delivery and home | Webots | 106 s, stopped 4.9 cm from home |
| Box in the aisle during a mission | Webots | Took a 6.8 m path around the shelf |
| Heading error after a 536° turn, wheels only | Webots | 1.19° |
| The same turn, wheels and gyro | Webots | 0.03° |
| Wall cells on the saved map within 5 cm of a real wall or shelf | Webots | 823 of 823 |
| Random paths compared with an independent shortest-path search | Offline | 60 of 60 equally short |
| Random drives that reached the goal | Offline | 80 of 80 |

A real robot would do worse, because real sensors and floors are less perfect.

## How it fits together

```mermaid
flowchart TD
    webots[Webots robot] <--> controller[Robot controller]
    controller -- wheels + gyro --> fusion[Sensor fusion]
    controller -- LiDAR --> localizer[Localizer]
    fusion -- odometry --> localizer
    saved[(Saved map)] --> localizer
    localizer -- map + position --> planner[Path planner]
    controller -- LiDAR --> planner
    mission[Delivery mission] -- goal --> planner
    planner -- path --> follower[Path follower]
    localizer -- position, or lost --> follower
    follower -- speed --> controller
    follower -- result --> mission
```

The mapper and SLAM are not in the picture. One of them runs once, before the other
programs, to make the saved map.

| Folder in `src/autonav_simulation` | What it holds |
|---|---|
| [`controllers/robot_controller`](src/autonav_simulation/controllers/robot_controller/README.md) | Drives the robot, publishes its sensors and stops for obstacles |
| [`estimation`](src/autonav_simulation/estimation/README.md) | Wheel and gyro fusion, extended Kalman filter and particle filter |
| [`mapping`](src/autonav_simulation/mapping/README.md) | Occupancy grid, mapper, SLAM and map files |
| [`localization`](src/autonav_simulation/localization/README.md) | Finding and following the robot on the saved map |
| `evaluation` | Records drives, compares the localization methods and tests SLAM |
| [`planning`](src/autonav_simulation/planning/README.md) | A* planner and live obstacle map |
| `following` | Pure pursuit and the path follower |
| `mission` | Delivery trip and its runner |
| `launch`, `rviz`, `urdf` | Startup, RViz views and robot description |
| `worlds`, `protos` | Webots worlds, warehouse objects and Pioneer 3-DX model |
| `test` | Tests of the two filters, SLAM and finding a moved robot |

## Run it

The project is developed with Webots R2025a on Windows and ROS 2 Jazzy on Ubuntu 24.04
in WSL2. It also needs the `webots_ros2_driver` package. Other setups are untested.

```bash
git clone https://github.com/M-adeelnasir/autonomous-robot-ros2.git ~/autonav_ws
cd ~/autonav_ws
./autonav build
```

Open `src/autonav_simulation/worlds/warehouse.wbt` in Webots and press **Real-time**.
Then start each program in its own terminal:

```bash
./autonav robot      # Terminal 1: robot and sensor fusion; wait for "You can drive now."
./autonav localize   # Terminal 2: find the robot on the saved map
./autonav plan       # Terminal 3: plan paths
./autonav follow     # Terminal 4: drive along each new path
./autonav view       # Terminal 5: show the map, path and robot in RViz
./autonav mission    # Terminal 6: pickup, delivery and home
```

For the distribution centre, open `distribution_center.wbt` instead and type
`export AUTONAV_MAP=distribution_center` in every terminal first. There you can also:

- start the robot without telling it where it is: `./autonav localize lost`
- [carry the robot away](docs/COMMANDS.md#carry-the-robot-away-while-it-drives) and see it
  find itself again
- [watch the particle filter](docs/COMMANDS.md#watch-the-particle-filter-find-the-robot)
  find a lost robot
- [build a map with SLAM](docs/COMMANDS.md#build-a-map-that-corrects-itself-slam) and see it
  straighten when the robot comes back

These need no simulator: `./autonav test` runs the tests, and `./autonav slam-test` compares
the maps with and without SLAM. For the second one, first record a drive with
`./autonav record <name>`, because recordings are not in the repository.

The repository already includes a saved map of each world. The
[command guide](docs/COMMANDS.md) shows how to make a new one, and what to do if something
goes wrong.

## Known limits

- `localize` first assumes that the robot starts at home. If that is wrong, it has to notice
  it and search.
- A robot that was moved drives on for about 2 s before it notices, and it forgets its goal.
- `warehouse.wbt` looks the same from both ends, so a lost robot can choose the wrong one.
- The extended Kalman filter has only run on recorded drives.
- SLAM repairs the map only when the robot comes back to a place it knows, and the planner
  cannot use the map while SLAM is still drawing it.
- New obstacles are treated as standing still.
- Nothing has been tested on a real robot yet.

The [roadmap](docs/ROADMAP.md) lists all known limits, the evidence behind each result
and what comes next.

## Credits

The Pioneer 3-DX model and textures come from
[Webots](https://github.com/cyberbotics/webots) by Cyberbotics Ltd. and are licensed for
use only with Webots. See their [source list](src/autonav_simulation/protos/pioneer3/README.md).

Created by [Adeel Nasir](https://github.com/M-adeelnasir).
