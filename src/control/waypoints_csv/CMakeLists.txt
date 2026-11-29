cmake_minimum_required(VERSION 3.0.2)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
project(waypoints_csv)

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++11)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  roslib
  std_msgs
  mavros_msgs
  geometry_msgs
  quadrotor_msgs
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

add_executable(waypoints_csv src/waypoints_csv.cpp)
target_link_libraries(waypoints_csv ${catkin_LIBRARIES})

add_executable(waypoints_yaml src/waypoints_yaml.cpp)
target_link_libraries(waypoints_yaml ${catkin_LIBRARIES})

add_executable(trajectory_publisher src/trajectory_publisher.cpp)
target_link_libraries(trajectory_publisher ${catkin_LIBRARIES})

add_executable(custom_trajectory_publisher src/custom_trajectory_publisher.cpp)
target_link_libraries(custom_trajectory_publisher ${catkin_LIBRARIES})

## Mark libraries for installation
## See http://docs.ros.org/melodic/api/catkin/html/howto/format1/building_libraries.html
install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## Mark other files for installation (e.g. launch and bag files, etc.)
install(DIRECTORY
  launch
  waypoints
  # myfile1
  # myfile2
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)