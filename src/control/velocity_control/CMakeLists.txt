cmake_minimum_required(VERSION 3.0.2)
project(velocity_control)

add_compile_options(-std=c++17)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  geometry_msgs
  mavros_msgs
)

catkin_package(
  CATKIN_DEPENDS roscpp geometry_msgs mavros_msgs
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(velocity_control_node
  src/velocity_control_node.cpp
)
target_link_libraries(velocity_control_node
  ${catkin_LIBRARIES}
)

install(TARGETS velocity_control_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
