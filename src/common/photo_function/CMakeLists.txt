cmake_minimum_required(VERSION 2.8.3)
project(photo_function)

## Compile as C++14, required for std::make_unique
add_compile_options(-std=c++14)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  geometry_msgs
  sensor_msgs
  cv_bridge
  image_transport
  message_generation
)

## Find OpenCV
find_package(OpenCV REQUIRED)

################################################
## Declare ROS messages, services and actions ##
################################################

## Generate services in the 'srv' folder
add_service_files(
  FILES
  GetFirmwareVersion.srv
  GetHardwareId.srv
  GetWorkMode.srv
  GetGimbalConfig.srv
  GetVideoEncodingParams.srv
  RotateGimbal.srv
  CenterGimbal.srv
  GetAttitude.srv
  SetAngle.srv
  SingleAxisControl.srv
  AutoFocus.srv
  ManualZoom.srv
  GetMaxZoom.srv
  GetCurrentZoom.srv
  TakePhoto.srv
  StartRecording.srv
  StopRecording.srv
  SetUtcTime.srv
  FormatSdCard.srv
  Reboot.srv
  GetConnectionStatus.srv
)

## Generate added messages and services with any dependencies listed here
generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
  sensor_msgs
)

###################################
## catkin specific configuration ##
###################################
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES photo_function
  CATKIN_DEPENDS roscpp rospy std_msgs geometry_msgs sensor_msgs cv_bridge image_transport message_runtime
  DEPENDS OpenCV
)

###########
## Build ##
###########

## Specify additional locations of header files
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

## Declare C++ libraries
add_library(usb_camera_sdk
  src/usb_camera_sdk.cpp
)
target_link_libraries(usb_camera_sdk
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)
add_dependencies(usb_camera_sdk ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_library(a8_mini_sdk
  src/a8_mini_sdk.cpp
)
target_link_libraries(a8_mini_sdk
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)
add_dependencies(a8_mini_sdk ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_library(triaxial_dual_spectrum_sdk
  src/triaxial_dual_spectrum_sdk.cpp
)
target_link_libraries(triaxial_dual_spectrum_sdk
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)
add_dependencies(triaxial_dual_spectrum_sdk ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Declare C++ executables
add_executable(usb_camera_service_node
  src/usb_camera_service_node.cpp
)
target_link_libraries(usb_camera_service_node
  usb_camera_sdk
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)
add_dependencies(usb_camera_service_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(a8_mini_service_node
  src/a8_mini_service_node.cpp
)
target_link_libraries(a8_mini_service_node
  a8_mini_sdk
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)
add_dependencies(a8_mini_service_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(triaxial_dual_spectrum_service_node
  src/triaxial_dual_spectrum_service_node.cpp
)
target_link_libraries(triaxial_dual_spectrum_service_node
  triaxial_dual_spectrum_sdk
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)
add_dependencies(triaxial_dual_spectrum_service_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

#############
## Install ##
#############

## Mark executables for installation
install(TARGETS 
  usb_camera_service_node
  a8_mini_service_node
  triaxial_dual_spectrum_service_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## Mark libraries for installation
install(TARGETS 
  usb_camera_sdk
  a8_mini_sdk
  triaxial_dual_spectrum_sdk
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
)

## Mark cpp header files for installation
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
  PATTERN ".svn" EXCLUDE
)

## Mark other directories for installation
install(DIRECTORY
  launch
  srv
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
