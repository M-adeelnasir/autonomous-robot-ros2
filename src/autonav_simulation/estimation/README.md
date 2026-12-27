# Estimation: from noisy sensors to one position

This folder combines the wheels, the gyro and the LiDAR. Only `fused_odometry.py` and
`heading_compare.py` use ROS.

| File | What it does |
|---|---|
| `gyro_heading.py` | Turns gyro rates into a heading and measures the gyro's bias at rest |
| `heading_fusion.py` | Combines wheel and gyro turning, and ignores slipping wheels |
| `fused_odometry.py` | ROS program that publishes the fused odometry |
| `heading_compare.py` | ROS program that prints the wheel and gyro headings side by side |
| `ekf.py` | Extended Kalman filter: one pose and how unsure it is |
| `particle_filter.py` | Particle filter: many guesses of the pose, where the best survive |

## Extended Kalman filter

The filter keeps one pose (x, y, heading) and a 3 x 3 matrix `P` that says how unsure it is.

1. **Predict.** Wheels and gyro move the pose. The doubt grows: `P = F P F^T + Q`, where `F`
   says how an old mistake changes the new pose and `Q` is the doubt this drive adds.
2. **Correct.** Scan matching measures the pose. `K = P (P + R)^-1` decides how far to move
   towards it, where `R` is the doubt of the measurement. `P` then becomes smaller.

It needs a rough starting position. At the moment it runs only on recorded drives.

## Particle filter

Every particle is one guess of the pose.

1. **Move.** Each guess drives like the robot, with its own small random mistake.
2. **Weigh.** Guesses from which the scan fits the map get more weight:
   `exp(-miss^2 / (2 s^2))`, where `miss` is the average distance from the scan to the walls.
3. **Resample.** Good guesses are copied and bad ones disappear.

A lost robot starts with 10,000 guesses all over the map. When they agree on one place,
500 are enough. `localization/particle_localizer.py` runs this filter on the robot.

## Comparing the methods

`evaluation/compare_methods.py` replays recorded drives through every method and scores each
one against the true position from Webots:

```bash
./autonav record my_drive   # while the robot runs in distribution_center.wbt
./autonav compare my_drive
```
