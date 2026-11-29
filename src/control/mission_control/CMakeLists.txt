cmake_minimum_required(VERSION 3.0.2)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
project(mission_control)

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++11)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  geometry_msgs
  mavros_msgs
  nav_msgs
  tf
)
catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES demo1
#  CATKIN_DEPENDS roscpp rospy std_msgs
#  DEPENDS system_lib
)

## Build ##
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_executable(mission_control src/mission_control_node.cpp src/mission_control.cpp)
target_link_libraries(mission_control ${catkin_LIBRARIES})
