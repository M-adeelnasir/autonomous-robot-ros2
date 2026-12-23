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

# Registers the package with ROS; must be the last line.
ament_package()