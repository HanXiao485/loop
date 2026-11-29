cmake_minimum_required(VERSION 3.0.2)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

project(ublox_serialization)

find_package(catkin REQUIRED COMPONENTS roscpp roscpp_serialization)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp roscpp_serialization)

install(DIRECTORY include/
  DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION}
  PATTERN ".svn" EXCLUDE
)
