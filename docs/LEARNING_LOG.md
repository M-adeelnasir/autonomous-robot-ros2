# Learning log

Updated: 2026-12-26. Introduced, practiced and understood are separate states.
Adeel implements the agreed development steps; the assistant explains, reviews
and diagnoses. Do not infer independent mastery from generated code or successful output.

## Current evidence

| Concept | Discussion/practice evidence | Review state |
|---|---|---|
| Files in WSL versus applications on Windows | World opened in Windows Webots; controller run in Ubuntu | Explained and practiced |
| External controller | Learner configured <extern>, connected the named robot and diagnosed startup order | Explained and practiced |
| ROS publishers/subscribers | Robot-name diagnostic, /cmd_vel callback and sensor-topic output | Practiced in learner implementation |
| Differential-drive kinematics | Requested body velocity converted into wheel rates; forward and turning motion reported | Explained and practiced |
| Encoders and wheel travel | Accumulated angles and radius-times-angle conversion; readings observed while moving/stopped | Explained and practiced |
| Wheel odometry | Successive wheel deltas accumulated into x, y and yaw; pure-logic checks passed | Explained and practiced; accuracy evaluation pending |
| Coordinate frames and TF | odom/base_link explanations revisited; tf2_echo and RViz display observed | Reviewed with examples; revisit as needed |
| Sensor models and mounting | so3 lookup response, metre conversion and fixed sensor offset discussed | Explained; real message inspected |
| Simulation time | /clock and stamped odometry/range observed; wall-time watchdog distinguished | Explained and practiced |
| Obstacle decision logic | Learner implemented ForwardObstacleGuard; invalid readings, threshold and latch checked | Adeel confirmed understanding on 2026-12-23 |
| Launch files | Learner created demo.launch.py; startup/shutdown reported working | Adeel confirmed understanding on 2026-12-23 |
| ROS parameters and launch arguments | Learner added stop_distance_m as a launch argument and read-only parameter; reported testing it | Practiced; commit requested by Adeel on 2026-12-23; explanation in own words pending |
| ROS packaging | Learner added package.xml and CMakeLists.txt from supplied code, built and launched by package name | Adeel confirmed understanding on 2026-12-23 |
| Robot description and QoS durability | Learner added robot_state_publisher from supplied code; RViz showed RobotModel status OK from /robot_description | Explained and practiced; commit requested by Adeel on 2026-12-23 |
| Sensor noise and median filtering | Learner added SonarMedianFilter from supplied code and ran an approach test; asked how five samples and the stop interact | Explained and practiced; commit requested by Adeel on 2026-12-23 |
| Warehouse world and the world/odom frame difference | Learner added warehouse.wbt from a supplied file and drove the centre aisle | Explained and practiced; commit requested by Adeel on 2026-12-23 |
| LiDAR scans, beam angles and TF | Learner added the LiDAR, scan conversion and RViz display from supplied code; worked through how robot heading plus beam angle keeps walls still in RViz | Explained and practiced; commit requested by Adeel on 2026-12-23 |
| Occupancy grids and Bresenham's line | Learner added the grid and mapper from supplied code, asked how cells_between works and reported testing the map | Adeel said they understood the grid file and requested the commit on 2026-12-24 |
| Gyro bias, integration and wheel slip | Learner added the gyro and heading comparison from supplied code, ran it in Webots, and asked about wheel slip versus noise and what a gyro can measure | Explained and practiced; commit requested by Adeel on 2026-12-24 |
| Heading fusion and slip detection | Learner added the fusion from supplied code, ran a turn, a push and a wall test in Webots, and fixed the wheel-angle display | Explained and practiced; commit requested by Adeel on 2026-12-24 |
| TF ownership | Learner moved the odom -> base_link transform to the fusion node from supplied code and mapped the warehouse with it | Explained and practiced; commit requested by Adeel on 2026-12-24 |
| Map files and ROS services | Learner added map saving from supplied code, met the missing-build mistake and saved a first map | Explained and practiced; commit requested by Adeel on 2026-12-24 |
| Scan matching and localization | Adeel added the saved-map reader, scan matcher and locator from supplied code, ran both in Webots and worked through each function up to find_pose | Explained and practiced; commit requested by Adeel on 2026-12-26 |
| Continuous localization and map -> odom | Adeel added the pose tracker and localizer from supplied code and ran them in Webots with a wrong start, a drive and a turn | Practiced; commit requested by Adeel on 2026-12-26 |
| Safety gap and A* path planning | Adeel added the planner from supplied code, ran both goals in Webots and saw the path in RViz | Practiced; commit requested by Adeel on 2026-12-26 |
| Path following with pure pursuit | Adeel added the follower from supplied code and drove to the delivery station and home in Webots; the sonar and LiDAR guard change was completed for Adeel on request | Practiced; commit requested by Adeel on 2026-12-26 |
| Delivery mission state machine | Adeel added the mission from supplied code and ran a full pickup, delivery and home trip in Webots | Practiced; commit requested by Adeel on 2026-12-26 |
| New obstacles and replanning | Adeel added the live map and the new planner from supplied code and tested a box in the aisle in Webots; the guard change was made for Adeel on request | Practiced; commit requested by Adeel on 2026-12-26 |
| SLAM | Future project topic | Not implemented |

## Verified checkpoint evidence

- Sonar: Adeel supplied range 0.748378 m against the known target.
- Assistant stationary connection diagnostic received three finite ranges:
  0.795757, 0.724453 and 0.799092 m; diagnostic controller was then stopped.
- Guard: pure-logic checks covered unavailable readings, valid-reading recovery,
  threshold equality and persistent latching. Adeel reported the log
  "Motion guard: obstacle stop latched" followed by stopped movement.
- Launch: Adeel reported expected startup/shutdown; ROS loaded the launch file
  and displayed its windows_ip and rviz arguments.
- Parameter: a launch with stop_distance_m:=0.50 logged "Configured stop distance: 0.50 m".
  A later approach logged "obstacle stop latched"; the stopped robot's odometry read x = 0.160 m,
  earlier than the roughly 0.24 m expected without sonar noise.
- Package: colcon build succeeded; installed folders matched source; the named launch ran
  the installed controller and passed the approach test above.
- RViz: the front marker draws blue because RViz 14.1.24 uses the first material in a link for
  every shape. A separate marker link with a fixed joint is now applied; its colour is not yet
  confirmed by screenshot.
- Filter: pure-logic checks passed. One filtered approach at 0.50 m latched at odometry x = 0.246 m,
  against 0.160 m in the earlier unfiltered run and 0.243 m expected without noise.
- Warehouse: with the robot stopped, odometry read x = 4.319 m. The averaged sonar distance to the
  end wall (0.477 m) implies about 4.316 m. This is a consistency check on one straight run,
  not a comparison with simulation ground truth.
- LiDAR: 25 scans per check compared with the box positions in warehouse.wbt, using the odometry pose.
  Median beam error was 1.0 cm at the start and 1.7 cm at yaw 37.4 degrees. The start pose could not
  reveal a mirrored scan because the room is symmetric; at 37.4 degrees mirroring gave 1.43 m.
- Mapping: the mapper's log shows scans from the Webots run were added. Adeel reported testing it;
  no screenshot or numeric comparison of that map is recorded.
- Gyro: the run's log measured a bias of 0.0050 rad/s. After the turn the wheels read 305.26 degrees and
  the corrected gyro 304.46. About 18 minutes after calibration the raw gyro read 605.65 degrees.
- Fusion: after one 536 degree turn a LiDAR fit gave a true heading of 175.63 degrees; fused read 175.60
  and the wheels 176.82. The gyro bias in the simulator is constant, so a real robot would do worse.
- Slip: a mouse push made fused_odometry.py report slip steps and ignore the wheels, but it also tipped
  the robot over, so the fused angle after it is not a true heading. Reversing into a wall made the robot
  climb it; the wheels then placed the robot beyond the wall. No level slip run has been measured.
- Fused mapping: after a 2.36 m drive and almost two turns, the LiDAR fit gave -116.19 degrees; fused read
  -116.19 and the wheels -114.97. Of 811 occupied cells, 806 were within 5 cm of a modelled wall or shelf
  and 5 were stray single hits outside the room. This is one run with a constant simulated gyro bias.
- Saved map: the first file covers what one robot position can see. Its occupied pixels all match the
  modelled room; the back wall and both shelf outer sides are incomplete.
- Controller split: Adeel asked the assistant to split the controller into modules and to add the autonav
  commands. Old and new code gave identical messages and motor commands in four fake-robot scenarios.
  It was later used in Webots for driving, turning and mapping.
- Localization: after a 3.48 m drive and a turn, a fit to the modelled room gave x = 3.490, y = -0.010 m and
  151.30 degrees. The locator found 3.53, -0.03 m and 151.2; odometry read 3.484, 0.000 and 151.16. Odometry
  was better on this short drive. A second pose, turned by 180 degrees, fitted the scan equally well.
- Continuous localization: with the robot still after the run, a fit to the modelled room gave x = 2.914, y = -0.009 m
  and 161.19 degrees; map -> base_link read 2.943, -0.040 m and 161.0. This is one short run.
- No measured collision-clearance margin, stopping-distance distribution,
  odometry RMSE or long-run reliability result has been established.

## Working method and commit gate

1. Explain the objective, inputs/outputs, relevant concepts and files.
2. Give a coherent learner implementation task.
3. Review actual code and test results; state what remains unverified.
4. Explain important decisions and add concise purpose/intent comments.
5. Wait for Adeel to confirm understanding before committing.
6. Record the verified checkpoint and then continue to the next agreed step.

A successful test or "move next" alone does not replace the understanding
confirmation. Adeel explicitly confirmed understanding and requested the
guard/launch checkpoint commit on 2026-12-23.

## Historical reset

The earlier generated integration was removed at Adeel's request because it did
not establish understanding. Current evidence above concerns the subsequent
learner-built code, not that removed implementation.
