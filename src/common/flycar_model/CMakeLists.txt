cmake_minimum_required(VERSION 3.0.2)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
project(flycar_model)

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++11)

# gazebo plugins 
include (FindPkgConfig)
if (PKG_CONFIG_FOUND)
  pkg_check_modules(XML libxml-2.0)
  # pkg_check_modules(OGRE OGRE)
  # pkg_check_modules(OGRE-Terrain OGRE-Terrain)
  # pkg_check_modules(OGRE-Paging OGRE-Paging)
else()
  message(FATAL_ERROR "pkg-config is required; please install it")
endif()

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  dynamic_reconfigure
  gazebo_dev
  gazebo_msgs
  gazebo_plugins
  gazebo_ros
  gazebo_ros_control
  roscpp
  std_msgs
  urdf
  xacro
)

