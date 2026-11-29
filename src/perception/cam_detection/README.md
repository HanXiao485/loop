# cam_detection

ROS1 package for grabbing Hikrobot industrial camera frames through MVS SDK and publishing ROS image topics for downstream YOLO detection.

## Published topics

- `/cam_detection/image_raw` (`sensor_msgs/Image`)
- `/cam_detection/camera_info` (`sensor_msgs/CameraInfo`)

## Build

```bash
cd /home/nv/ROS1/ifc_plus
source /opt/ros/noetic/setup.bash
catkin_make --pkg cam_detection
source devel/setup.bash
```

## Run

```bash
roslaunch cam_detection cam_detection.launch
```

Default camera IP is `192.168.144.9`.

Manual exposure time can be set in microseconds. The default is `10000` us
(10 ms); use `exposure_time_us:=0` to leave the camera's current exposure
unchanged. Manual exposure disables automatic exposure. For example:

```bash
roslaunch cam_detection cam_detection.launch exposure_time_us:=5000
```

The camera node logs the requested exposure, applied value, and supported
range at startup.

This node uses MVS Python SDK. Confirm import directory exists:

```bash
ls /opt/MVS/Samples/aarch64/Python/MvImport
```

## Common launch overrides

```bash
roslaunch cam_detection cam_detection.launch \
  ip:=192.168.144.9 \
  image_topic:=/yolo/image_raw frame_id:=hik_camera_link
```

If your SDK path is different from default:

```bash
roslaunch cam_detection cam_detection.launch \
  sdk_python_path:=/opt/MVS/Samples/64/Python/MvImport
```

## For YOLO node

Subscribe to `/cam_detection/image_raw`.

```bash
roslaunch cam_detection yolo_onnx.launch
```

`use_cuda` defaults to `true`. CUDA mode uses TensorRT directly, so it also
works with the Jetson system OpenCV build that lacks CUDA DNN support. Building
this mode requires the TensorRT 8.5 SDK (`NvInfer.h`, `NvOnnxParser.h`,
`libnvinfer`, `libnvonnxparser`) and CUDA runtime headers/library. CMake reports
`cam_detection: TensorRT CUDA inference enabled` when these are available.
The engine is built at startup; this can take several minutes. Wait for
`CUDA inference ready: TensorRT ..., GPU=...` before sending images.
CUDA initialization failures stop the node with an error instead of falling
back to CPU. The current backend accepts static float32 ONNX input with shape
`[1,3,input_height,input_width]` and one float32 detection output.

To select CPU explicitly:

```bash
roslaunch cam_detection yolo_onnx.launch use_cuda:=false
```

The bundled `best.onnx` expects 1024×1024 input and produces YOLO output
`[1, 7, 21504]`. On OpenCV 4.5, the node corrects the imported detection
head's spatial Scale axis to match ONNX broadcasting. Without this correction,
the first inference fails in `shape_utils.hpp` with a `total` assertion.
The correction is applied only when the constant and input shapes match this
broadcast pattern; model weights and detection thresholds are unchanged.

## LiDAR projection visualization

Run the synchronized LiDAR-to-camera projection node:

```bash
roslaunch cam_detection pixel_to_lidar_point.launch
```

It publishes the depth-colored projection overlay as a `sensor_msgs/Image` on:

```text
/cam_detection/lidar_projection_image
```

Near points are red, middle-distance points are green, and far points are blue. In RViz,
add an `Image` display and select `/cam_detection/lidar_projection_image` as its topic.
The displayed depth range and point radius can be changed with:

```bash
roslaunch cam_detection pixel_to_lidar_point.launch \
  visualization_min_depth:=0.5 \
  visualization_max_depth:=30.0 \
  visualization_point_radius:=2
```


## Take photos
save node
```bash
rosrun image_view image_saver image:=/cam_detection/image_raw _filename_format:=/home/nv/ROS1/ifc_plus/data/%06d.jpg _save_all_image:=false
```
```bash
rosservice list | grep /save
```
```bash
rosservice call /image_saver/save "{}"
```
