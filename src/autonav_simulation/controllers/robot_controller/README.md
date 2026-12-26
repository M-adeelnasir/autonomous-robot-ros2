# Robot controller

This program connects the Webots robot to ROS. `demo.launch.py` starts it.

## Which file does what

| File | Its one job | Uses |
|---|---|---|
| `robot_controller.py` | Runs the main loop and calls the other files | Everything below |
| `pioneer_hardware.py` | Talks to Webots: motors, encoders, sonar, LiDAR, gyro | Webots |
| `robot_node.py` | Talks to ROS: parameters, `/cmd_vel`, all published topics, TF | ROS |
| `velocity_command.py` | Keeps the newest speed request, limits it, and drops it after 0.5 s | Plain Python |
| `motion_guard.py` | Stops the robot when the sonar or the LiDAR sees an obstacle too close | Plain Python |
| `differential_drive.py` | Turns robot speed into left and right wheel speeds | Plain Python |
| `odometry.py` | Works out x, y and heading from the wheel angles | Plain Python |
| `sonar.py` | Turns sonar responses into metres and smooths them | Plain Python |
| `lidar_scan.py` | Puts a LiDAR sweep into the order ROS expects and finds the nearest thing ahead | Plain Python |

Only one file knows about Webots, and only `robot_node.py` builds ROS messages.
On a real robot, `pioneer_hardware.py` is the main file to replace.

## What happens in each step

Webots runs one step every 32 ms of simulation time.

```text
/cmd_vel --> velocity_command --> motion_guard --> differential_drive --> wheels
                                       ^
            nearer of: sonar --> median filter
                       LiDAR strip straight ahead

wheel angles --> odometry --> /odom and TF
LiDAR (every third step) --> lidar_scan --> /scan
gyro --> /imu/data
```

In `robot_controller.py`, these are three functions, always in this order:

1. `drive`: choose a safe speed and send it to the wheels.
2. `publish_sensors`: send the clock and sensor readings to ROS.
3. `update_odometry`: update the position and send it to ROS.

## Where to look when you want to change something

- **Speed limits or the command timeout:** `velocity_command.py`
- **Wheel size or distance between the wheels:** `differential_drive.py`
- **When the robot stops for an obstacle:** `motion_guard.py`
- **A new sensor:** read it in `pioneer_hardware.py`, publish it in `robot_node.py`,
  and call both from `publish_sensors`
