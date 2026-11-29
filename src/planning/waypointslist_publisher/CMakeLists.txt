cmake_minimum_required(VERSION 3.0.2)
project(waypointslist_publisher)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  mavros_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(waypointslist_publisher
  src/waypointslist_publisher.cpp
)

target_link_libraries(waypointslist_publisher
  ${catkin_LIBRARIES}
)
