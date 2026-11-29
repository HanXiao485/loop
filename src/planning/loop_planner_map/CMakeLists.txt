cmake_minimum_required(VERSION 3.0.2)
project(loop_planner_map)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  nav_msgs
  geometry_msgs
  std_msgs
  mavros_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  pointcloud_detection_map
)

catkin_package(
  CATKIN_DEPENDS
    roscpp
    nav_msgs
    geometry_msgs
    std_msgs
    mavros_msgs
    visualization_msgs
    tf2
    tf2_ros
    tf2_geometry_msgs
    pointcloud_detection_map
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(loop_planner_map_node src/loop_planner_map_node.cpp)

target_link_libraries(loop_planner_map_node
  ${catkin_LIBRARIES}
)

add_dependencies(loop_planner_map_node
  ${catkin_EXPORTED_TARGETS}
  pointcloud_detection_map_generate_messages_cpp
)

install(TARGETS loop_planner_map_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
