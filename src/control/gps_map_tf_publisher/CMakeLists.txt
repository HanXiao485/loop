cmake_minimum_required(VERSION 2.8.3)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
project(gps_map_tf_publisher)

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

add_executable(gps_map_tf_publisher src/gps_map_tf_publisher.cpp)
target_link_libraries(gps_map_tf_publisher ${catkin_LIBRARIES})
