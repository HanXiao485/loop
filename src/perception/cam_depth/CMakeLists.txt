cmake_minimum_required(VERSION 3.5)
project(cam_depth)

find_package(catkin REQUIRED COMPONENTS roscpp rospy sensor_msgs)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc)
find_package(CUDA REQUIRED)
find_path(TENSORRT_INCLUDE_DIR NvInfer.h PATH_SUFFIXES aarch64-linux-gnu)
find_library(TENSORRT_LIBRARY nvinfer)
if(NOT TENSORRT_INCLUDE_DIR OR NOT TENSORRT_LIBRARY)
  message(FATAL_ERROR "TensorRT development libraries are required")
endif()

catkin_package(CATKIN_DEPENDS roscpp rospy sensor_msgs)
add_executable(depth_anything_node src/depth_anything_node.cpp)
set_target_properties(depth_anything_node PROPERTIES CXX_STANDARD 14 CXX_STANDARD_REQUIRED YES)
target_include_directories(depth_anything_node PRIVATE ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS} ${CUDA_INCLUDE_DIRS} ${TENSORRT_INCLUDE_DIR})
target_link_libraries(depth_anything_node ${catkin_LIBRARIES} ${OpenCV_LIBRARIES}
  ${CUDA_CUDART_LIBRARY} ${TENSORRT_LIBRARY})
install(TARGETS depth_anything_node RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

catkin_install_python(PROGRAMS scripts/depth_anything_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config model
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  FILES_MATCHING
  PATTERN "*.launch"
  PATTERN "*.yaml"
  PATTERN "*.onnx"
  PATTERN "*.engine"
)