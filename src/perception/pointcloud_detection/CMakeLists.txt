cmake_minimum_required(VERSION 3.0.2)
project(pointcloud_detection)

add_compile_options(-std=c++14 -O3 -Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  std_msgs
  geometry_msgs
  visualization_msgs
  pcl_ros
  pcl_conversions
  tf2_ros
  tf2_sensor_msgs
  message_generation
)

find_package(PCL REQUIRED)

add_message_files(
  FILES
    SteelBarInfo.msg
    SteelBarInfoArray.msg
)

generate_messages(
  DEPENDENCIES
    std_msgs
    geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS roscpp sensor_msgs std_msgs geometry_msgs visualization_msgs pcl_ros pcl_conversions tf2_ros tf2_sensor_msgs message_runtime
  DEPENDS PCL
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

add_executable(pointcloud_segmentation src/pointcloud_segmentation.cpp)
add_dependencies(pointcloud_segmentation ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(pointcloud_segmentation ${catkin_LIBRARIES} ${PCL_LIBRARIES})

add_executable(pointcloud_detection src/pointcloud_detection.cpp)
add_dependencies(pointcloud_detection ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(pointcloud_detection ${catkin_LIBRARIES} ${PCL_LIBRARIES})

add_executable(pointcloud_steel_bar src/pointcloud_steel_bar.cpp)
add_dependencies(pointcloud_steel_bar ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(pointcloud_steel_bar ${catkin_LIBRARIES} ${PCL_LIBRARIES})

install(TARGETS pointcloud_segmentation pointcloud_detection pointcloud_steel_bar
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
