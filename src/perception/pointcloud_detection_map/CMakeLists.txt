cmake_minimum_required(VERSION 3.0.2)
project(pointcloud_detection_map)

add_compile_options(-std=c++14 -O3 -Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  message_generation
  pcl_conversions
  pcl_ros
  roscpp
  rospy
  sensor_msgs
  std_msgs
  visualization_msgs
)

find_package(PCL REQUIRED)

add_message_files(
  FILES
    SteelBarInfo.msg
    SteelBarInfoArray.msg
)

generate_messages(
  DEPENDENCIES
    geometry_msgs
    std_msgs
)

catkin_package(
  CATKIN_DEPENDS geometry_msgs message_runtime pcl_conversions pcl_ros roscpp rospy sensor_msgs std_msgs visualization_msgs
  DEPENDS PCL
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

add_executable(pointcloud_detection_map_node src/pointcloud_detection_map_node.cpp)
add_dependencies(pointcloud_detection_map_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(pointcloud_detection_map_node ${catkin_LIBRARIES} ${PCL_LIBRARIES})

install(TARGETS pointcloud_detection_map_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

catkin_install_python(PROGRAMS
  scripts/pointcloud_detection_map_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})