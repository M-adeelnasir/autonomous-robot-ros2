# AutoNav roadmap

Updated: 2026-12-31. This page lists what works today, the evidence for it, the known
limitations and what comes next.

One passing test does not prove accuracy or robustness, so each row says what was checked.

## Current position

In simulation, the robot maps a small warehouse, finds itself on the saved map, plans and
follows paths, drives around new obstacles and completes a delivery mission.

| Capability | Current implementation and evidence |
|---|---|
| Pioneer scene and Windows/Ubuntu connection | External controller connected; robot name and 32 ms timestep observed |
| Velocity commands | /cmd_vel drives differential wheel rates; forward driving and turning tested in Webots |
| Command timeout | Stale commands become zero velocity; evaluated in the stepping loop |
| Encoder odometry | Pure Python WheelOdometry; baseline, straight travel, turning and changed-direction checks passed |
| Pose/velocity reporting | /odom received; timestamps use Webots simulation time; covariance values remain uncalibrated assumptions |
| Coordinate transforms | odom -> base_link received via TF; fixed base_link -> front_left_sonar mounting published |
| RViz | Saved labelled frames and schematic URDF RobotModel from /robot_description; screenshot showed status OK; the front marker has its own fixed-joint link so RViz can draw it orange (colour not yet confirmed by screenshot) |
| Front-left sonar | so3 response converted to Range metres; known obstacle yielded readings around 0.75 m |
| Sonar filter | Pure Python five-sample median feeds the guard and /autonav/sonar/front_left_filtered; over 245 stationary samples its standard deviation was 0.026 m against 0.046 m raw |
| Obstacle guard | Forward requests need a usable distance, the nearer of the filtered sonar and the LiDAR strip ahead; <= 0.35 m blocks forward motion but still allows turning, so the robot can drive around the obstacle; it replaced a latch that needed a restart, and the new rule has only been checked with a fake robot; the LiDAR was added after a slanted shelf gave no sonar echo and held the robot in the aisle; the same corner was then passed in Webots |
| Startup recipe | Source-path demo.launch.py starts controller and optional RViz; startup and shutdown tested; ROS --show-args check passed |
| Startup configuration | stop_distance_m launch argument sets a read-only ROS parameter (default 0.35 m); 0.50 m reached the controller at startup; pure-logic checks passed at both thresholds; one approach at 0.50 m logged a latched stop at odometry x = 0.160 m |
| ROS package installation | autonav_simulation builds with ament_cmake and installs its files under share/; launched by name and driven in one approach test; robot_state_publisher supplies the URDF on /robot_description, so no absolute home path remains |
| Initial warehouse | warehouse.wbt: 6 x 5 m room, two shelves, 1.5 m aisle, named pickup and delivery stations; one aisle drive latched at odometry x = 4.319 m; pioneer_base.wbt remains the sensor-test scene |
| LiDAR | 360 beams published on /scan about 10 times per simulated second, warehouse.wbt only; against the modelled walls and shelves the median beam error was 1.0 cm at the start pose and 1.7 cm after a 37 degree turn; mirroring the turned scan raised it to 1.43 m, so left and right are correct |
| Occupancy grid | Pure Python log-odds grid and mapper.py build /map from /scan and TF; pure-logic checks passed; with a simulated robot and perfect odometry, 95% of occupied cells were within 2.5 cm of a modelled wall or shelf; also run in Webots; the fused-pose row below gives the first measured Webots map |
| Gyro | Turning rate published on /imu/data with a deliberate 0.005 rad/s bias, warehouse.wbt only; heading_compare.py measures the bias at rest and prints wheel and gyro headings; in one Webots run they read 305.26 and 304.46 degrees after a turn, while the uncorrected gyro drifted to 605.65; the fusion row below gives the check against the true heading |
| Heading fusion | fused_odometry.py publishes /odom_fused: 0.9 gyro and 0.1 wheels per step, gyro only when they disagree by more than 0.1 rad/s; after one 536 degree turn on level ground the error against a LiDAR fit to the modelled walls was 0.03 degrees fused and 1.19 degrees wheels only |
| Fused pose in TF | fusion:=true lets fused_odometry.py publish odom -> base_link instead of the controller; after one 2.36 m drive and almost two turns a LiDAR fit put the heading error under 0.02 degrees (wheels only 1.22) and the position error near 1 cm; 806 of 811 occupied map cells were within 5 cm of a modelled wall or shelf |
| Saved map | The /autonav/save_map service writes maps/warehouse.pgm and .yaml in the ROS map format; in the first Webots save all 412 occupied pixels were within 5 cm of a modelled wall or shelf, but the robot had not moved, so 62 percent of the free floor was known |
| Controller structure | The single controller script is split into robot_controller.py and small modules for hardware, ROS, commands, kinematics and sonar; in four fake-robot scenarios every message and motor command matched the old script; it has since driven, mapped and turned in Webots |
| Run commands | The autonav script starts, drives and saves the map with short commands; used in Webots for driving, turning, mapping and locating; back is untested; docs/COMMANDS.md explains when to use each |
| Full warehouse map | maps/warehouse.pgm and .yaml from a drive through the aisle on 2026-12-25: all 823 occupied cells within 5 cm of a modelled wall or shelf, 92 percent of the free floor known; the areas behind both shelves are missing |
| Finding the robot on the map | locate_robot.py matches one LiDAR scan to the saved map near a starting guess; in Webots, a guess 36 cm and 15 degrees wrong was corrected to about 4.5 cm and 0.1 degrees of the true pose |
| Continuous localization | localizer.py corrects odometry with every used scan and publishes map -> odom; in Webots it recovered from a start 36 cm and 15 degrees wrong, and after a 2.9 m drive and a turn it was about 4 cm and 0.2 degrees from the true pose; with 3 percent odometry error added in a simulated 14 m drive it stayed within 5 cm |
| Path planning | grid_planner.py keeps 0.40 m from walls (0.35 m until obstacle avoidance was added) and finds the shortest grid path with A*; 60 of 60 random paths on the saved map matched an independent shortest-path search; in Webots it planned 4.94 m from the start to the delivery station and refused a goal inside a shelf; path_planner.py takes goals on /goal_pose and publishes /plan; navigation.rviz shows the map and path |
| Path following | pure_pursuit.py aims 0.30 m ahead on the path and path_follower.py sends speeds on /cmd_vel; it stops at the goal, without a path, or when localization goes silent; in 80 random simulated drives all reached the goal, with the body at least 5 cm from a wall; in Webots it drove to the delivery station, home and back again, and stopped 8.7 cm from the last goal by a LiDAR fit |
| Delivery mission | delivery_mission.py is a small state machine and mission_runner.py sends one goal at a time, waiting for the follower's answer on /drive_result; with a fake robot a full trip finished, and a blocked robot and a stopped localizer each ended the mission with the right reason; in Webots pickup, delivery and home took 106 s, and the robot stopped 4.9 cm from home by a LiDAR fit |
| New obstacles | live_map.py compares LiDAR hits with the saved map and path_planner.py plans again when a new obstacle is within 0.35 m of the path ahead; it also uses unknown floor once the LiDAR sees it is free; in Webots, with a box in the aisle, the robot took a 6.8 m path around the shelf and finished the mission, and in another mission it planned again while driving; with a fake robot it refused to drive when the only known way was blocked |
| Localization test | record_drive.py saves the sensors with the true position from Webots, and compare_methods.py replays the same drive through every method; on a recorded 12.1 m mission scan matching was off by 1.9 cm on average; with chosen wheel errors added, wheels only averaged 24.2 cm, wheels and gyro 8.1 cm and scan matching still 1.9 cm |
| Extended Kalman filter | ekf.py predicts with wheels and gyro and corrects with scan matching; only replayed on recorded drives, not yet run on the robot; with worse wheels it averaged 1.9 cm on the mission and 2.2 cm on the turns, against 1.9 and 2.4 cm for scan matching; both share an offset of about 2 cm in x between the saved map and the true position |
| Particle filter | particle_filter.py moves, weighs and resamples many guesses, and particle_localizer.py runs it live and shows them in RViz; on the recorded drives it averaged 1.8 to 2.2 cm, about the same as scan matching and the EKF; with an unknown start and worse wheels it found the robot in 20 of 20 tries on two recordings; live in Webots it found a robot that was not at home while it turned, 2.5 cm from the true position after a short drive, and with a known start it drove 2 m to a goal; it has not been tested in warehouse.wbt, whose two ends look the same |
| Hard localization tests | hard_tests.py adds slipping wheels, LiDAR noise, blocked beams and wrong starts to one recorded mission; no method wins everywhere: scan matching is best when the robot slides (2.3 cm average against 3.3 cm for the EKF and 4.8 cm for the particle filter), the particle filter is best with 30% blocked beams (1.6 against 2.5 and 3.6 cm), and only a particle filter that starts as lost survives a start wrong by 1.5 m and 90 degrees; the doubt per metre in both filters was raised after the first run on the same recording; the new value is not yet tested live in Webots |
| Find, follow and search again | find_and_follow.py follows with scan matching and searches with the particle filter when 20 scans in a row miss the walls by more than 15 cm; on a recorded mission it was right again after 30 of 30 simulated kidnappings, in 10 s on average and 21 s at most, with no false alarm when 30% of the beams were blocked; live in Webots the robot was carried away twice, stopped or turned by itself, was found about 2 cm from the true position and then reached a new goal; not tested in warehouse.wbt |
| SLAM | slam.py keeps a key pose every 30 cm or 15 degrees, loop_finder.py matches its scan with older ones and pose_graph.py shares the mistake over all poses; a loop must be possible, fit well and be confirmed by a second key pose; on the recorded 12 m mission with worse wheels and no gyro the key poses were off by 1.3 cm on average instead of 24.0, and 99 percent of the wall cells were right instead of 35; slam_mapper.py was tested with recorded Webots drives played as live topics; in one live Webots run with drift SLAM was 7 cm and 3.5 degrees off when the robot was 2.1 m from its start, and 1.7 cm and 0.3 degrees off at 0.7 m, where 97 percent of the wall cells were within 5 cm of a wall on the older map instead of 38; not tested in warehouse.wbt, whose two ends look the same |

## Next step

1. Test SLAM in warehouse.wbt, whose two ends look the same.
2. Let the planner use the map while SLAM is still drawing it, so the robot can explore by itself.

## Full project direction

| Phase | Scope | State |
|---|---|---|
| 1 | Foundation, robot description, simulation integration, warehouse and packaging | In progress |
| 2 | Sensors, differential-drive motion, odometry and visualization | In progress |
| 3 | State estimation, wheel/IMU fusion, custom filters and comparison with robot_localization | Heading fusion and particle filter on the robot; EKF on recorded drives only |
| 4 | Occupancy grids, SLAM, saved maps and localization | Occupancy grid, SLAM, saved map and continuous localization |
| 5 | Custom planning/tracking and Nav2 goal navigation | Path planning and path following |
| 6 | Dynamic obstacles, recovery, diagnostics and failure handling | Replanning around new obstacles only |
| 7 | Pickup/delivery mission state machine, actions, feedback and cancellation | Fixed pickup, delivery and home trip only |
| 8 | Monitoring backend, dashboard and mission history | Not started |
| 9 | Expanded reproducible scenarios, benchmarks and engineering reports | Not started |
| 10 | Purposeful AI/RL comparisons | Future extension |
| 11 | Multi-robot coordination | Future extension |
| 12 | Physical hardware integration and separate hardware validation | Future extension |

Testing and documentation run throughout development rather than waiting until phase 9.

## Known limitations

- The five-sample sonar median reduces early stops from noise but adds about 64 ms of delay.
  One filtered approach has been measured; the spread of stopping positions is only simulated.
- Odometry assumes rolling without slip; trajectory error against simulation ground truth is unmeasured.
- The sonar model uses one ray angled 10 degrees left; it does not cover the robot footprint.
- A sonar error, or no usable distance from either sensor, holds forward motion. Reverse and rotation-only commands always pass through.
- After an obstacle stop, forward motion starts again by itself as soon as the way is clear.
- Command timeout and obstacle guard run in the same controller loop; no independent stopping system exists.
- The URDF is a schematic visual body, not calibrated robot geometry.
- The guard's LiDAR strip is 0.24 m wide, narrower than the robot, so an obstacle that only touches a side can be missed.
- LiDAR beams that graze shelf corners can be metres off, because a tiny angle change decides what they hit.
- The normal mapper trusts the odom -> base_link pose completely, so drift bends the map; `slam` corrects it.
- SLAM repairs drift only after the robot comes back near a place where it was before.
- SLAM needs more time for longer drives: with 300 key poses, one repair took 0.8 s.
- If somebody moves the robot during SLAM, the map is spoiled and must be started again.
- SLAM accepts a wrong loop when a place that looks the same is within the possible drift, at most 1.5 m.
- A few cells outside the room were marked occupied by single scans; the cause is unknown.
- The mapper must be restarted whenever the controller restarts, because simulation time and odometry start again.
- Scan matching and the EKF need a starting guess within about 0.4 m and 20 degrees; only the particle filter can find a lost robot, and `localize` starts it when the scans do not fit.
- `particles` cannot find the robot again if somebody moves it; `localize` can.
- A moved robot drives on with a wrong position for about 2 s before it notices, and the mission or goal is given up.
- Planned paths follow grid cells, so they have sharp corners, and unknown floor behind the shelves is used only after the LiDAR has seen that it is free.
- New obstacles within 0.15 m of a saved wall are ignored, and so is anything the LiDAR's height misses.
- If the aisle is blocked before the robot has seen the floor behind the shelves, the planner finds no path.
- Obstacles are treated as standing still; nothing predicts where a moving one will go.
- The warehouse looks the same when turned by 180 degrees, so a scan alone fits two opposite places.
- Position accuracy on the map is limited to a few centimetres by the 5 cm cells.
- The simulated gyro bias is constant; a real one changes slowly with time and temperature.
- Fusion is off by default and needs warehouse.wbt, because the sensor-test world has no gyro.
- Distance still comes only from the wheels, so a blocked or pushed robot gets a wrong position.
- The fused heading is valid only while the robot is level; nothing detects tilt or a fall.
- The 0.9 weight and 0.1 rad/s slip limit were chosen by hand.
- The follower cuts corners by up to about 13 cm in simulation, and random goals near walls can make the guard hold the robot.
- A mission has fixed stops and gives up at the first failure; stopping it does not cancel the drive in progress.
- Only the EKF, the particle filter, finding a moved robot and SLAM have automatic tests in the repository.
- No hardware deployment exists yet.
