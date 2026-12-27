# Localization: finding the robot on a saved map

A pose is three numbers: x, y and heading. This folder finds the robot's pose by
comparing LiDAR scans with a saved map.

![Matching one LiDAR scan with the saved map](../../../docs/images/localization-matching.png)

| File | What it does |
|---|---|
| `saved_map.py` | Loads the map and works out how far every cell is from a wall |
| `scan_matcher.py` | Finds the pose where one scan fits the map best |
| `pose_tracker.py` | Keeps the pose correct while the robot drives |
| `localizer.py` | ROS program that follows the robot all the time |
| `particle_localizer.py` | The same with the particle filter from `estimation/particle_filter.py`; it can find a lost robot |
| `locate_robot.py` | ROS program that finds the robot once, from a guess that is wrong on purpose |

Only the last three files use ROS.

## Step 1: how far is each cell from a wall?

When the map is loaded, `SavedMap` stores the distance from every 5 cm cell to its
nearest wall, up to 0.5 m. The search asks for these distances many thousands of times,
so looking up a ready answer saves a lot of time. The 0.5 m limit stops one bad beam from
spoiling the whole score.

## Step 2: how good is one guess?

`average_miss` places the scan on the map as if the robot stood at the guessed pose.
It returns the average distance from each beam's end to the nearest wall.

A small example with three beams that end 2 cm, 4 cm and 30 cm from a wall:

```text
average miss = (2 + 4 + 30) / 3 = 12 cm
```

A good guess gives a small number, because every beam should end on a wall.

## Step 3: which guess is the best?

`find_pose` searches in two rounds:

1. **Coarse:** it tries poses up to 0.4 m and 20° around the first guess, in steps of
   0.1 m and 5°.
2. **Fine:** it starts at the best one and halves the steps five times, down to about
   3 mm and 0.2°.

## Step 4: keep it correct while driving

![Position error with and without LiDAR correction](../../../docs/images/localization-tracking.png)

For each scan it uses, `PoseTracker`:

1. Makes a guess from the newest odometry and the last known correction.
2. Lets `find_pose` look for a better pose near that guess.
3. Moves 20% of the way to the pose it found, so one odd scan cannot make the robot jump.
4. Remembers the new correction for the next scan.

If the best fit still misses by more than 10 cm, the scan is ignored and the robot uses
odometry until a scan fits again.

`localizer.py` publishes the correction as the `map -> odom` transform. Together with
`odom -> base_link` from the odometry, it gives the robot's place on the map.

## Run it

Start the robot first, then:

```bash
./autonav locate     # find the robot once
./autonav localize   # follow it while it drives
```

The two pictures use the real map and code with simulated scans. To draw them again, run
this from the top folder of the repository. It needs `matplotlib`.

```bash
python3 docs/images/make_localization_images.py
```

## Limits

- It needs a starting guess within about 0.4 m and 20°.
- The room looks the same when turned by 180°, so one scan fits two opposite places.
- The 5 cm cells limit the accuracy to a few centimetres.
