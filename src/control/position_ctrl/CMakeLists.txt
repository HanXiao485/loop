cmake_minimum_required(VERSION 3.0.2)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
project(position_ctrl)

message(STATUS "---------------------------------------------------")
message(STATUS "1. CMAKE_SOURCE_DIR: ${CMAKE_SOURCE_DIR}") # 项目源码根目录
message(STATUS "2. CMAKE_BINARY_DIR: ${CMAKE_BINARY_DIR}") # 项目构建目录
message(STATUS "3. CMAKE_CURRENT_SOURCE_DIR: ${CMAKE_CURRENT_SOURCE_DIR}") # 当前 CMakeLists.txt 所在源码目录
message(STATUS "4. CMAKE_CURRENT_BINARY_DIR: ${CMAKE_CURRENT_BINARY_DIR}") # 当前 CMakeLists.txt 所在构建目录
message(STATUS "5. CMAKE_CURRENT_LIST_DIR: ${CMAKE_CURRENT_LIST_DIR}") # 当前 CMakeLists.txt 文件路径
message(STATUS "6. CMAKE_MODULE_PATH: ${CMAKE_MODULE_PATH}") # 第三方模块路径
message(STATUS "---------------------------------------------------")

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  livox_ros_driver
  message_filters
  mavros_msgs
  nav_msgs
  roscpp
  rospy
  sensor_msgs
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
)
find_package(Eigen3 REQUIRED) 

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++17)

catkin_package(
  INCLUDE_DIRS include
#  LIBRARIES manager_gui
  CATKIN_DEPENDS geometry_msgs livox_ros_driver message_filters mavros_msgs nav_msgs roscpp rospy sensor_msgs std_msgs tf2 tf2_geometry_msgs tf2_ros
#  DEPENDS system_lib
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_executable(waypoint_navigator src/waypoint_navigator.cpp)
target_link_libraries(waypoint_navigator ${catkin_LIBRARIES})

add_executable(laserscan src/laserscan.cpp)
target_link_libraries(laserscan ${catkin_LIBRARIES})

add_executable(map src/map.cpp)
target_link_libraries(map ${catkin_LIBRARIES})

add_executable(velocity_limit src/velocity_limit.cpp)
target_link_libraries(velocity_limit ${catkin_LIBRARIES})

add_executable(waypoint_navigator_loop src/waypoint_navigator_loop.cpp)
target_link_libraries(waypoint_navigator_loop ${catkin_LIBRARIES})

add_executable(lio_map_align src/lio_map_align.cpp)
add_dependencies(lio_map_align ${catkin_EXPORTED_TARGETS})
target_link_libraries(lio_map_align ${catkin_LIBRARIES})

add_executable(livox_time_sync src/livox_time_sync.cpp)
add_dependencies(livox_time_sync ${catkin_EXPORTED_TARGETS})
target_link_libraries(livox_time_sync ${catkin_LIBRARIES})

install(TARGETS lio_map_align livox_time_sync
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# Mark other files for installation (e.g. launch and bag files, etc.)
install(DIRECTORY
  launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
