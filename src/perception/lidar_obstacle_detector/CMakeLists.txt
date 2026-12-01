cmake_minimum_required(VERSION 3.16)
project(lidar_obstacle_detector VERSION 2.0.0 LANGUAGES C CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

option(LOD_WITH_OPENMP "Parallelise per-cluster work with OpenMP" ON)

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS
  common
  filters
  search
  kdtree
  sample_consensus
  segmentation
)
if(LOD_WITH_OPENMP)
  find_package(OpenMP)
endif()

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  visualization_msgs
  nav_msgs
  pcl_conversions
  tf2_ros
  tf2_eigen
  dynamic_reconfigure
  pointcloud_detection
)
find_package(autoware_msgs QUIET)

generate_dynamic_reconfigure_options(cfg/obstacle_detector.cfg)

catkin_package(
  INCLUDE_DIRS core/include
  LIBRARIES lidar_obstacle_detector_core
  CATKIN_DEPENDS
    roscpp
    sensor_msgs
    visualization_msgs
    nav_msgs
    pcl_conversions
    tf2_ros
    tf2_eigen
    dynamic_reconfigure
    pointcloud_detection
  DEPENDS Eigen3 PCL
)

add_library(lod_patchworkpp STATIC
  third_party/patchworkpp/src/patchworkpp.cpp
  third_party/patchworkpp/src/plane_fit.cpp
)
set_target_properties(lod_patchworkpp PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(lod_patchworkpp PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/third_party/patchworkpp/include
)
target_link_libraries(lod_patchworkpp PUBLIC Eigen3::Eigen)
target_compile_options(lod_patchworkpp PRIVATE -w)

add_library(lidar_obstacle_detector_core
  core/src/config.cpp
  core/src/hungarian.cpp
  core/src/learned_detector.cpp
  core/src/obstacle_detector.cpp
  core/src/occupancy.cpp
  core/src/patchworkpp_segmenter.cpp
  core/src/tracker.cpp
  core/src/types.cpp
)
set_target_properties(lidar_obstacle_detector_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(lidar_obstacle_detector_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/core/include
  ${PCL_INCLUDE_DIRS}
)
target_compile_definitions(lidar_obstacle_detector_core PUBLIC ${PCL_DEFINITIONS})
target_compile_options(lidar_obstacle_detector_core PRIVATE -Wall -Wextra)
target_link_libraries(lidar_obstacle_detector_core
  PUBLIC ${PCL_LIBRARIES} Eigen3::Eigen
  PRIVATE lod_patchworkpp
)
if(OpenMP_CXX_FOUND)
  target_link_libraries(lidar_obstacle_detector_core PUBLIC OpenMP::OpenMP_CXX)
endif()

add_executable(obstacle_detector_node ros1/obstacle_detector_node.cpp)
target_include_directories(obstacle_detector_node PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(obstacle_detector_node
  lidar_obstacle_detector_core
  ${catkin_LIBRARIES}
)
add_dependencies(obstacle_detector_node
  ${PROJECT_NAME}_gencfg
  ${catkin_EXPORTED_TARGETS}
)

if(autoware_msgs_FOUND)
  target_compile_definitions(obstacle_detector_node PRIVATE LOD_HAVE_AUTOWARE)
  target_include_directories(obstacle_detector_node PRIVATE ${autoware_msgs_INCLUDE_DIRS})
  add_dependencies(obstacle_detector_node ${autoware_msgs_EXPORTED_TARGETS})
endif()

install(TARGETS obstacle_detector_node lidar_obstacle_detector_core
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY core/include/ DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION})
install(DIRECTORY launch rviz meshes
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  PATTERN "*.launch.py" EXCLUDE
  PATTERN "*ros2*" EXCLUDE
)