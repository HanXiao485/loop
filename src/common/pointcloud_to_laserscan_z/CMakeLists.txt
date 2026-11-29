cmake_minimum_required(VERSION 3.0.0)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
project(pointcloud_to_laserscan_z)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_sensor_msgs
  pcl_ros
)

catkin_package(
  CATKIN_DEPENDS roscpp sensor_msgs tf2 tf2_ros tf2_sensor_msgs nav_msgs
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(pointcloud_to_laserscan_z src/pointcloud_to_laserscan_z.cpp)
target_link_libraries(pointcloud_to_laserscan_z ${catkin_LIBRARIES})

add_executable(pointcloud_to_map src/pointcloud_to_map.cpp)
target_link_libraries(pointcloud_to_map ${catkin_LIBRARIES})
