cmake_minimum_required(VERSION 3.5)
project(linorobot2_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/map_viewer.py
  DESTINATION share/${PROJECT_NAME}/scripts
)

# Launched as a ROS executable (Node(package=..., executable=...)).
install(
  PROGRAMS scripts/object_detector.py scripts/agv_mode_manager.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
