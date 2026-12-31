# Installs the simulation files so ROS can find them by package name.
# Nothing is compiled here.
cmake_minimum_required(VERSION 3.8)
project(autonav_simulation)

find_package(ament_cmake REQUIRED)

# Keep the folder layout: the launch file locates other files relative to itself.
install(
  DIRECTORY controllers launch protos rviz urdf worlds
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
  PATTERN "__pycache__" EXCLUDE
)

# Programs go here so "ros2 run" can start them; the mapper imports its neighbour file.
install(
  PROGRAMS mapping/mapper.py mapping/occupancy_grid.py
           mapping/map_file.py mapping/pose_graph.py
           mapping/loop_finder.py mapping/slam.py mapping/slam_mapper.py
           localization/locate_robot.py localization/scan_matcher.py
           localization/saved_map.py localization/pose_tracker.py
           localization/localizer.py localization/particle_localizer.py
           localization/particle_tracker.py localization/find_and_follow.py
           following/path_follower.py following/pure_pursuit.py
           mission/mission_runner.py mission/delivery_mission.py
           planning/path_planner.py planning/grid_planner.py planning/live_map.py
           estimation/heading_compare.py estimation/gyro_heading.py
           estimation/fused_odometry.py estimation/heading_fusion.py
           estimation/ekf.py estimation/particle_filter.py
           evaluation/record_drive.py evaluation/drive_recording.py
           evaluation/compare_methods.py evaluation/methods.py
           evaluation/hard_tests.py evaluation/slam_test.py
  DESTINATION lib/${PROJECT_NAME}
)

# Registers the package with ROS; must be the last line.
ament_package()
