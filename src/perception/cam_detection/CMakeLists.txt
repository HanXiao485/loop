cmake_minimum_required(VERSION 3.5)
project(cam_detection)

find_package(catkin REQUIRED COMPONENTS
  cv_bridge
  geometry_msgs
  image_transport
  message_filters
  roscpp
  rospy
  sensor_msgs
  std_msgs
)

find_package(OpenCV 4.5 REQUIRED)

catkin_package(
  CATKIN_DEPENDS cv_bridge geometry_msgs message_filters roscpp rospy sensor_msgs std_msgs image_transport
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

add_executable(pixel_to_lidar_point_node
  src/pixel_to_lidar_point_node.cpp
)

add_executable(yolo_onnx_node
  src/yolo_onnx_node.cpp
)
set_target_properties(yolo_onnx_node PROPERTIES CXX_STANDARD 14 CXX_STANDARD_REQUIRED YES)

# Keep CPU builds usable on machines without the Jetson CUDA/TensorRT SDK.
find_path(TENSORRT_INCLUDE_DIR NvInfer.h PATH_SUFFIXES aarch64-linux-gnu)
find_path(CUDA_RUNTIME_INCLUDE_DIR cuda_runtime_api.h HINTS /usr/local/cuda/include)
find_library(TENSORRT_LIBRARY nvinfer)
find_library(TENSORRT_ONNX_LIBRARY nvonnxparser)
find_library(CUDA_RUNTIME_LIBRARY cudart HINTS /usr/local/cuda/lib64)
if(TENSORRT_INCLUDE_DIR AND CUDA_RUNTIME_INCLUDE_DIR AND TENSORRT_LIBRARY AND TENSORRT_ONNX_LIBRARY AND CUDA_RUNTIME_LIBRARY)
  target_compile_definitions(yolo_onnx_node PRIVATE CAM_DETECTION_TENSORRT)
  target_include_directories(yolo_onnx_node PRIVATE ${TENSORRT_INCLUDE_DIR} ${CUDA_RUNTIME_INCLUDE_DIR})
  target_link_libraries(yolo_onnx_node ${TENSORRT_LIBRARY} ${TENSORRT_ONNX_LIBRARY} ${CUDA_RUNTIME_LIBRARY})
  message(STATUS "cam_detection: TensorRT CUDA inference enabled")
else()
  message(WARNING "cam_detection: TensorRT/CUDA SDK not found; use_cuda=true will fail explicitly")
endif()

target_link_libraries(pixel_to_lidar_point_node
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)
target_link_libraries(yolo_onnx_node
  ${roscpp_LIBRARIES}
  ${image_transport_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

install(TARGETS pixel_to_lidar_point_node yolo_onnx_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

catkin_install_python(PROGRAMS
  scripts/hik_mvs_camera_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

install(DIRECTORY model
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  FILES_MATCHING PATTERN "*.onnx" PATTERN "*.engine")
