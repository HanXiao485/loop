cmake_minimum_required(VERSION 2.8.3)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
project(slove_rt)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  sensor_msgs
  nav_msgs
  geometry_msgs
  tf
  tf2_ros
  tf2_geometry_msgs
  message_filters
  eigen_conversions
)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(slove_rt src/slove_rt.cpp)
target_link_libraries(slove_rt ${catkin_LIBRARIES})
