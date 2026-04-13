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
  laser_geometry
  tf
  tf2
  tf2_ros
  tf2_sensor_msgs
  tf2_geometry_msgs
  nav_msgs
  actionlib
  move_base_msgs
  cv_bridge
  image_transport
)

# Find jsoncpp for service response formatting
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP REQUIRED jsoncpp)

add_service_files(
  FILES
  SaveMap.srv
  LoadMap.srv
  ListMaps.srv
  DeleteMap.srv
  ClearRegion.srv
  SaveRoute.srv
  LoadRoute.srv
  ListRoutes.srv
  DeleteRoute.srv
  ExecuteGoal.srv
  MoveTimed.srv
  ToggleFollower.srv
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS geometry_msgs roscpp rospy sensor_msgs std_msgs std_srvs message_runtime laser_geometry tf tf2 tf2_ros tf2_sensor_msgs tf2_geometry_msgs nav_msgs actionlib move_base_msgs cv_bridge image_transport
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${JSONCPP_INCLUDE_DIRS}
)

## Build C++ Nodes
add_executable(lidar_skill_node src/lidar_skill_node.cpp)
target_link_libraries(lidar_skill_node ${catkin_LIBRARIES} ${JSONCPP_LIBRARIES})
add_dependencies(lidar_skill_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(safe_move_node src/safe_move_node.cpp)
target_link_libraries(safe_move_node ${catkin_LIBRARIES} ${JSONCPP_LIBRARIES})
add_dependencies(safe_move_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(route_skill_node src/route_skill_node.cpp)
target_link_libraries(route_skill_node ${catkin_LIBRARIES} ${JSONCPP_LIBRARIES})
add_dependencies(route_skill_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(lidar_follower_node src/lidar_follower_node.cpp)
target_link_libraries(lidar_follower_node ${catkin_LIBRARIES})
add_dependencies(lidar_follower_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(depth_follower_node src/depth_follower_node.cpp)
target_link_libraries(depth_follower_node ${catkin_LIBRARIES})
add_dependencies(depth_follower_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(obstacle_stop_node src/obstacle_stop_node.cpp)
target_link_libraries(obstacle_stop_node ${catkin_LIBRARIES})
add_dependencies(obstacle_stop_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})


catkin_install_python(PROGRAMS
  scripts/robot_beacon.py
  scripts/move_skill_server.py
  scripts/web_host.py
  scripts/map_manager.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

