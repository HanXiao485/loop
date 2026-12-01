# cam_depth

Depth Anything V2 metric VKITTI inference for ROS Noetic camera images.
The default node is C++ TensorRT GPU inference (FP32), tested on Jetson Orin
with CUDA 11.4 and TensorRT 8.5.2. It does not link cv_bridge and therefore
avoids loading conflicting OpenCV versions. Image preprocessing, output
resizing and ROS publication run on CPU; model inference runs on GPU.

## Setup

Install TensorRT/CUDA development libraries and OpenCV 4 before building.
Run from the workspace root. Python dependencies are only needed for offline
model conversion, reference tests and the retained Python CPU implementation:

```bash
source /opt/ros/noetic/setup.bash
python3 -m pip install --user -r src/perception/cam_depth/requirements.txt
python3 src/perception/cam_depth/scripts/prepare_tensorrt_model.py \
  src/perception/cam_depth/model/depth_anything_v2_metric_vkitti_vits.onnx \
  src/perception/cam_depth/model/depth_anything_v2_metric_vkitti_vits_trt.onnx
/usr/src/tensorrt/bin/trtexec \
  --onnx=src/perception/cam_depth/model/depth_anything_v2_metric_vkitti_vits_trt.onnx \
  --buildOnly --workspace=512 \
  --saveEngine=src/perception/cam_depth/model/depth_anything_v2_metric_vkitti_vits_trt.engine
catkin_make --pkg cam_depth -j2
source devel/setup.bash
roslaunch cam_depth cam_depth.launch
```

Conversion and engine building are one-time steps; the engine has already been
built on the target machine. Rebuild after changing the model, GPU, CUDA or
TensorRT version. Engines are device/version-specific and loaded as trusted
local artifacts. Missing/incompatible engines cause an explicit startup error;
there is no silent CPU fallback.

TensorRT 8.5 cannot import ONNX opset-17 LayerNormalization directly. The
conversion script expands 28 last-axis normalization nodes to equivalent
standard operations, retains the original model and checks numerical agreement
on two deterministic inputs (observed max absolute error approximately 1.4e-5).

The original model must be present at
`model/depth_anything_v2_metric_vkitti_vits.onnx` within this package.
The bundled model has a fixed 518 x 518 input; do not change input dimensions
unless supplying a compatible model.

## Topics And Parameters

- Input: `/cam_detection/image_raw` (`sensor_msgs/Image`).
- Depth: `/cam_depth/depth`, `32FC1`, model-predicted meters.
- Visualization: `/cam_depth/depth_visualization`, `mono8`, clipped to 0..80 m.
- Outputs match the source image size, timestamp and frame ID. ROS publisher
  sequence numbers are independent across topics.
- Launch arguments: `image_topic`, `depth_topic`, `depth_visualization_topic`,
  `engine_path`, `gpu_device`, `input_width`, `input_height`, `max_depth_m`.
- The input subscriber has queue size 1 to limit pending images.

On the target machine, FP32 GPU inference plus transfer measured approximately
148 ms and complete callback processing approximately 192 ms with 2448 x 2048
output. An eight-frame live subscription measured 4.86 FPS, versus approximately
0.18 FPS for the previous Python CPU node. These figures depend on concurrent
workloads, power mode and GPU clocks. A same-input TensorRT/original ONNX test
passed rtol=0.005, atol=0.005 (observed maximum absolute difference 0.0273 m).
Metric accuracy on the real camera is not validated by successful inference;
VKITTI training-domain predictions should be checked against measured ranges.

## Checks

The Python unit tests cover the retained CPU implementation's image helpers,
not the C++ TensorRT backend. GPU validation above used live ROS output and a
same-input comparison of the serialized engine against the original ONNX.

```bash
python3 src/perception/cam_depth/test/test_preprocessing.py
rostopic hz /cam_depth/depth
rosrun image_view image_view image:=/cam_depth/depth_visualization
```