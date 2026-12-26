# Planning: safe paths around walls and new obstacles

![A new path around a box in the aisle, shown in RViz](../../../docs/images/obstacle-avoidance.png)

*Black is the saved map, red is the live LiDAR scan, pink marks things that are not on
the map, and green is the planned path.*

| File | What it does |
|---|---|
| `grid_planner.py` | Marks the safe cells and finds the shortest path with A* |
| `live_map.py` | Compares LiDAR scans with the saved map to find new obstacles |
| `path_planner.py` | ROS program that takes goals and publishes paths |

Only `path_planner.py` uses ROS.

## How a path is made

1. **Keep a safe distance.** Every cell closer than 0.40 m to a wall or an obstacle is
   not allowed. The planner can then treat the robot as a single point.
2. **Search with A\*.** From each cell the robot can move to its 8 neighbours. A* always
   continues with the cell whose distance so far plus straight-line distance to the goal
   is smallest, so it finds the shortest path without checking the whole map.

If there is no safe path, the planner says so and the robot does not drive.

## How new obstacles are handled

1. Each scan is placed on the map using the robot's position.
2. Three hits in the same cell, more than 0.15 m from every known wall, make a new
   obstacle.
3. When beams pass through an obstacle's cell again, it has gone, so it is removed.
4. If a new obstacle is within 0.35 m of the path ahead, the planner makes a new path.

Floor that was not seen while mapping can also be used, once the LiDAR sees that it is
free.

## Run it

Start the robot and the localizer first, then:

```bash
./autonav plan               # Terminal 3
./autonav goal 4.0 -1.75     # Terminal 4: x and y on the map, in metres
```

The robot only drives if `./autonav follow` is also running.

## Limits

- Obstacles are treated as standing still.
- Anything above or below the height of the LiDAR is not seen.
- If the aisle is blocked before the robot has seen the floor behind the shelves, it
  finds no path.
