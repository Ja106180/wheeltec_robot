cmake_minimum_required(VERSION 3.0.2)
project(openclaw_wheeltec)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  roscpp
  rospy
  sensor_msgs
  std_msgs
  std_srvs
  message_generation
)

add_service_files(
  FILES
  ListMaps.srv
  SaveMap.srv
  LoadMap.srv
  DeleteMap.srv
  ClearRegion.srv
  MoveTimed.srv
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS geometry_msgs roscpp rospy sensor_msgs std_msgs std_srvs message_runtime
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

catkin_install_python(PROGRAMS
  scripts/lidar_skill_server.py
  scripts/robot_beacon.py
  scripts/move_skill_server.py
  scripts/safe_move_server.py
  scripts/web_host.py
  scripts/map_manager.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
