cmake_minimum_required(VERSION 3.0.2)
project(siyi_gimbal_ros)

add_compile_options(-std=c++14 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  std_srvs
  geometry_msgs
  message_generation
)

add_message_files(
  FILES
  GimbalAttitude.msg
  GimbalStatus.msg
)

add_service_files(
  FILES
  AutoFocus.srv
  ManualMove.srv
  SetAngle.srv
  SetMode.srv
  SetZoom.srv
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp std_msgs std_srvs geometry_msgs message_runtime
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_library(siyi_gimbal_sdk
  src/protocol.cpp
  src/transport.cpp
  src/client.cpp
)
add_dependencies(siyi_gimbal_sdk ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(siyi_gimbal_sdk ${catkin_LIBRARIES})

add_executable(siyi_gimbal_node src/siyi_gimbal_node.cpp)
add_dependencies(siyi_gimbal_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(siyi_gimbal_node siyi_gimbal_sdk ${catkin_LIBRARIES} pthread)

install(TARGETS siyi_gimbal_sdk siyi_gimbal_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
