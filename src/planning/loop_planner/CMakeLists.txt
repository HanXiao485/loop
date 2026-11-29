cmake_minimum_required(VERSION 3.0.2)
project(loop_planner)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  nav_msgs
  geometry_msgs
  std_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  pointcloud_detection
)

catkin_package(
  CATKIN_DEPENDS
    pointcloud_detection
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(loop_planner_base
  src/loop_planner_base.cpp
)

add_executable(loop_planner
  src/loop_planner.cpp
)

target_link_libraries(loop_planner_base
  ${catkin_LIBRARIES}
)

add_dependencies(loop_planner_base
  ${catkin_EXPORTED_TARGETS}
)

target_link_libraries(loop_planner
  ${catkin_LIBRARIES}
)

add_dependencies(loop_planner
  ${catkin_EXPORTED_TARGETS}
  pointcloud_detection_generate_messages_cpp
)
