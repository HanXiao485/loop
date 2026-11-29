# Photo Function - 摄像头控制 ROS 包

这个 ROS 包提供了对摄像头的完整控制接口，通过 ROS 服务的方式封装了摄像头功能。目前支持 SIYI A8 Mini 摄像头、USB摄像头和三轴双光摄像头，并具备良好的扩展性以支持其他类型的摄像头。

## 功能特性

### 设备信息
- 获取固件版本
- 获取硬件ID
- 获取工作模式
- 获取云台配置信息
- 获取视频编码参数

### 云台控制
- 云台旋转控制
- 云台回中
- 获取云台姿态（角度和角速度）
- 设置云台角度
- 单轴控制

### 相机控制
- 自动对焦
- 手动变焦
- 获取最大变焦倍数
- 获取当前变焦倍数
- 拍照
- 开始/停止录像

### USB摄像头特性
- **动态连接**: 支持热插拔，启动时无需摄像头，后续插入后自动连接
- **智能重连**: 拔插摄像头后自动尝试重新连接
- **录像恢复**: 录像过程中摄像头断开后会尝试重连并继续录像
- **多种传输格式**: 同时发布原始图像和压缩图像，支持RViz传输选择
- **实时图像流**: 自动发布ROS图像话题，支持实时图像查看和处理

### 三轴双光摄像头特性
- **TCP协议控制**: 基于TCP协议进行云台和相机控制
- **RTSP流支持**: 支持RTSP实时视频流获取和图像发布
- **云台控制**: 支持三轴云台的精确角度控制和速度控制
- **双光成像**: 支持可见光和红外双光谱成像
- **实时图像发布**: 自动发布ROS图像话题，支持实时图像查看
- **录像功能**: 支持设备端录像和本地录像双重保存

### 系统管理
- 设置UTC时间
- 格式化SD卡
- 重启设备
- 获取连接状态

## 支持的摄像头类型

- **a8_mini**: SIYI A8 Mini 摄像头（支持所有功能）
- **usb_camera**: USB摄像头（支持拍照和录像功能，支持动态连接）
- **triaxial_dual_spectrum**: 三轴双光摄像头（基于TCP协议，支持云台控制和双光成像）

## 包结构

```
src/common/photo_function/
├── CMakeLists.txt              # 构建配置
├── package.xml                 # 包依赖配置
├── README.md                   # 使用说明文档
├── launch/
│   └── camera.launch          # 摄像头统一启动文件（支持A8 Mini、USB摄像头和三轴双光摄像头）
├── scripts/
│   ├── a8_mini_service_node.py           # A8 Mini 服务节点
│   ├── usb_camera_service_node.py        # USB摄像头服务节点
│   ├── triaxial_dual_spectrum_service_node.py  # 三轴双光摄像头服务节点
│   ├── test_usb_camera.py                # USB摄像头测试脚本
│   └── camera_error_node.py              # 错误处理节点
├── camera_control/
│   ├── a8_mini_sdk.py                    # A8 Mini SDK
│   ├── usb_camera_sdk.py                 # USB摄像头SDK
│   └── triaxial_dual_spectrum_sdk.py     # 三轴双光摄像头SDK
└── srv/                        # 服务定义文件 (21个)
    ├── GetFirmwareVersion.srv  # 设备信息相关
    ├── GetHardwareId.srv
    ├── GetWorkMode.srv
    ├── GetGimbalConfig.srv
    ├── GetVideoEncodingParams.srv
    ├── RotateGimbal.srv        # 云台控制相关
    ├── CenterGimbal.srv
    ├── GetAttitude.srv
    ├── SetAngle.srv
    ├── SingleAxisControl.srv
    ├── AutoFocus.srv           # 相机控制相关
    ├── ManualZoom.srv
    ├── GetMaxZoom.srv
    ├── GetCurrentZoom.srv
    ├── TakePhoto.srv
    ├── StartRecording.srv
    ├── StopRecording.srv
    ├── SetUtcTime.srv          # 系统管理相关
    ├── FormatSdCard.srv
    ├── Reboot.srv
    └── GetConnectionStatus.srv
```

## 安装与编译

1. 确保此包位于 ROS 工作空间的 `src` 目录下
2. 编译工作空间：
```bash
cd /path/to/your/catkin_ws
catkin_make
# 或者使用 catkin build
catkin build photo_function
```

3. 设置环境变量：
```bash
source devel/setup.bash
```

## 快速开始

### 摄像头选择建议

| 摄像头类型 | 适用场景 | 主要特点 | 默认IP地址 |
|-----------|---------|---------|-----------|
| **triaxial_dual_spectrum** | 专业监控、安防、工业检测 | 三轴云台控制、双光成像、TCP协议 | 192.168.42.114 |
| **a8_mini** | 航拍、专业摄影 | 完整功能支持、高精度云台 | 192.168.144.25 |
| **usb_camera** | 开发测试、简单应用 | 即插即用、动态连接 | N/A |

### 快速启动

**1. 启动三轴双光摄像头（推荐用于专业应用）：**
```bash
roslaunch photo_function camera.launch
```

**2. 启动A8 Mini摄像头（推荐用于航拍）：**
```bash
roslaunch photo_function camera.launch camera_type:=a8_mini
```

**3. 启动USB摄像头（推荐用于开发测试）：**
```bash
roslaunch photo_function camera.launch camera_type:=usb_camera
```

## 使用方法

### 启动摄像头服务

**启动三轴双光摄像头（默认）：**
```bash
roslaunch photo_function camera.launch
```

**启动三轴双光摄像头（显式指定类型）：**
```bash
roslaunch photo_function camera.launch camera_type:=triaxial_dual_spectrum
```

**使用自定义IP地址启动三轴双光摄像头：**
```bash
roslaunch photo_function camera.launch camera_type:=triaxial_dual_spectrum camera_ip:=192.168.42.114
```

**启动 A8 Mini 摄像头：**
```bash
roslaunch photo_function camera.launch camera_type:=a8_mini
```

**使用自定义IP地址启动 A8 Mini 摄像头：**
```bash
roslaunch photo_function camera.launch camera_type:=a8_mini camera_ip:=192.168.144.25
```

**启动 USB 摄像头：**
```bash
roslaunch photo_function camera.launch camera_type:=usb_camera
```

**使用自定义参数启动 USB 摄像头：**
```bash
roslaunch photo_function camera.launch camera_type:=usb_camera camera_index:=1 image_width:=1280 image_height:=720 save_path:=/home/user/photos
```

**禁用图像发布：**
```bash
roslaunch photo_function camera.launch camera_type:=usb_camera publish_image:=false
```

**自定义图像话题：**
```bash
roslaunch photo_function camera.launch camera_type:=usb_camera image_topic:=/my_camera/image publish_rate:=15.0
```

**使用自定义节点名称：**
```bash
roslaunch photo_function camera.launch camera_type:=usb_camera node_name:=my_camera
```


### 启动参数说明

**通用参数：**
- `camera_type`: 摄像头类型，默认为 "triaxial_dual_spectrum"，可选值: "a8_mini", "usb_camera", "triaxial_dual_spectrum"
- `node_name`: ROS节点名称，默认为 "camera_service"

**通用摄像头参数（所有摄像头共享）：**
- `save_path`: 保存路径，默认为 "$(find photo_function)/data/image"
- `publish_image`: 是否发布图像话题，默认为 true

**A8 Mini 摄像头专用参数：**
- `camera_ip`: 摄像头IP地址，默认为 "192.168.144.25"
- `enable_rtsp`: 是否启用RTSP流处理，默认为 false
- `image_topic`: 图像话题名称，默认为 "/camera_data"
- `frame_id`: 图像帧ID，默认为 "a8_mini_cam"
- `publish_rate`: 图像发布频率，默认为 30.0 Hz

**USB 摄像头专用参数：**
- `camera_index`: 摄像头设备索引，默认为 0
- `image_width`: 图像宽度，默认为 1920
- `image_height`: 图像高度，默认为 1080
- `fps`: 帧率，默认为 30
- `image_topic`: 图像话题名称，默认为 "/usb_cam/image_raw"
- `frame_id`: 图像帧ID，默认为 "usb_cam"
- `publish_rate`: 图像发布频率，默认为 10.0 Hz

**三轴双光摄像头专用参数：**
- `camera_ip`: 摄像头IP地址，默认为 "192.168.42.114"
- `camera_port`: 摄像头端口，默认为 49125
- `enable_rtsp`: 是否启用RTSP流处理，默认为 true
- `image_topic`: 图像话题名称，默认为 "/camera_data"
- `frame_id`: 图像帧ID，默认为 "camera"
- `publish_rate`: 图像发布频率，默认为 30.0 Hz

### 服务列表

启动后，以下服务将可用（使用绝对路径）：

#### 设备信息服务（仅A8 Mini支持）
- `/camera/get_firmware_version` - 获取固件版本
- `/camera/get_hardware_id` - 获取硬件ID
- `/camera/get_work_mode` - 获取工作模式
- `/camera/get_gimbal_config` - 获取云台配置
- `/camera/get_video_encoding_params` - 获取视频编码参数

#### 云台控制服务（A8 Mini和三轴双光摄像头支持）
- `/camera/rotate_gimbal` - 云台旋转控制
- `/camera/center_gimbal` - 云台回中
- `/camera/get_attitude` - 获取云台姿态
- `/camera/set_angle` - 设置云台角度
- `/camera/single_axis_control` - 单轴控制

#### 相机控制服务
- `/camera/auto_focus` - 自动对焦（仅A8 Mini支持）
- `/camera/manual_zoom` - 手动变焦
- `/camera/get_max_zoom` - 获取最大变焦倍数（仅A8 Mini支持）
- `/camera/get_current_zoom` - 获取当前变焦倍数（仅A8 Mini支持）
- `/camera/take_photo` - 拍照（所有摄像头支持）
- `/camera/start_recording` - 开始录像（所有摄像头支持）
- `/camera/stop_recording` - 停止录像（所有摄像头支持）

#### 系统管理服务
- `/camera/set_utc_time` - 设置UTC时间（A8 Mini和三轴双光摄像头支持）
- `/camera/format_sd_card` - 格式化SD卡（仅A8 Mini支持）
- `/camera/reboot` - 重启设备（仅A8 Mini支持）
- `/camera/get_connection_status` - 获取连接状态（所有摄像头支持）

#### 话题服务
- `/photo_mode` (std_msgs/Int8) - 拍照模式话题，data=1执行拍照
- `/photo_state` (std_msgs/Int8) - 拍照状态反馈话题，data=1拍照完成，data=0拍照失败

### 使用示例

#### 命令行调用示例

```bash
# 获取连接状态
rosservice call /camera/get_connection_status

# 获取固件版本
rosservice call /camera/get_firmware_version

# 云台回中
rosservice call /camera/center_gimbal

# 设置云台角度（偏航30度，俯仰-15度）
rosservice call /camera/set_angle "yaw_angle: 30.0
pitch_angle: -15.0"

# 获取云台姿态
rosservice call /camera/get_attitude

# 拍照
rosservice call /camera/take_photo

# 手动变焦（放大）
rosservice call /camera/manual_zoom "direction: 1"

# 自动对焦（坐标 640, 480）
rosservice call /camera/auto_focus "x: 640
y: 480"
```

#### Python 客户端示例

```python
#!/usr/bin/env python3
import rospy
from photo_function.srv import *

# 初始化节点
rospy.init_node('camera_client')

# 等待服务可用
rospy.wait_for_service('/camera/get_connection_status')

# 调用服务
try:
    # 获取连接状态
    service = rospy.ServiceProxy('/camera/get_connection_status', GetConnectionStatus)
    response = service()
    print(f"连接状态: {response.is_connected}")
    
    # 拍照
    service = rospy.ServiceProxy('/camera/take_photo', TakePhoto)
    response = service()
    if response.success:
        print("拍照成功")
    else:
        print("拍照失败")
        
except rospy.ServiceException as e:
    print(f"服务调用失败: {e}")
```

#### C++ 客户端示例

```cpp
#include <ros/ros.h>
#include "photo_function/TakePhoto.h"
#include "photo_function/GetConnectionStatus.h"

int main(int argc, char **argv)
{
    ros::init(argc, argv, "camera_client");
    ros::NodeHandle nh;
    
    // 等待服务可用
    ros::service::waitForService("/camera/get_connection_status");
    
    // 创建服务客户端
    ros::ServiceClient status_client = nh.serviceClient<photo_function::GetConnectionStatus>("/camera/get_connection_status");
    ros::ServiceClient photo_client = nh.serviceClient<photo_function::TakePhoto>("/camera/take_photo");
    
    // 调用服务
    photo_function::GetConnectionStatus status_srv;
    if (status_client.call(status_srv))
    {
        ROS_INFO("连接状态: %s", status_srv.response.is_connected ? "已连接" : "未连接");
        
        if (status_srv.response.is_connected)
        {
            photo_function::TakePhoto photo_srv;
            if (photo_client.call(photo_srv))
            {
                if (photo_srv.response.success)
                    ROS_INFO("拍照成功");
                else
                    ROS_WARN("拍照失败");
            }
        }
    }
    
    return 0;
}
```

## 扩展性设计

本包采用模块化设计，支持轻松添加新的摄像头类型：

### 添加新摄像头类型的步骤

1. **创建新的服务节点文件**
   - 在 `scripts/` 目录下创建新的服务节点文件，如 `new_camera_service_node.py`
   - 实现相应的服务回调函数

2. **创建新的SDK文件**
   - 在 `camera_control/` 目录下创建新的SDK文件，如 `new_camera_sdk.py`
   - 实现摄像头的具体控制逻辑

3. **更新launch文件**
   - 在 `camera.launch` 中添加新的 `<group>` 条件判断
   - 更新支持的摄像头类型列表

4. **更新CMakeLists.txt**
   - 将新的脚本文件添加到 `catkin_install_python` 和 `install` 部分

### 示例：添加简单摄像头支持

```xml
<!-- 在 camera.launch 中添加 -->
<group if="$(eval arg('camera_type') == 'simple')">
    <node name="$(arg node_name)" pkg="photo_function" type="simple_camera_service_node.py" output="screen">
        <param name="camera_ip" value="$(arg camera_ip)" />
    </node>
</group>
```

## 服务返回值格式

所有服务都返回一个 `success` 字段表示操作是否成功，以及相应的数据字段。

### 示例服务返回值

```yaml
# GetFirmwareVersion 服务返回
success: true
camera_version: "1.2.3"
gimbal_version: "2.1.0"

# TakePhoto 服务返回
success: true

# GetConnectionStatus 服务返回
success: true
is_connected: true
```

## USB 摄像头测试

提供了专门的测试脚本来验证USB摄像头功能：

**测试服务功能：**
```bash
# 先启动USB摄像头服务
roslaunch photo_function camera.launch camera_type:=usb_camera

# 在另一个终端运行测试
rosrun photo_function test_usb_camera.py
```

**测试话题功能：**
```bash
# 先启动USB摄像头服务
roslaunch photo_function camera.launch camera_type:=usb_camera

# 在另一个终端运行话题测试
rosrun photo_function test_usb_camera.py topic
```

**手动测试拍照话题：**
```bash
# 发送拍照指令
rostopic pub /photo_mode std_msgs/Int8 "data: 1"

# 查看拍照状态反馈
rostopic echo /photo_state
```

### 图像流查看

USB摄像头启动后会自动发布图像流，你可以使用以下方式查看：

**使用image_view查看图像：**
```bash
# 安装image_view（如果未安装）
sudo apt-get install ros-noetic-image-view

# 查看图像流
rosrun image_view image_view image:=/usb_cam/image_raw
```

**查看图像话题信息：**
```bash
# 列出图像话题
rostopic list | grep image

# 查看图像话题信息
rostopic info /usb_cam/image_raw

# 查看图像发布频率
rostopic hz /usb_cam/image_raw
```

**在RViz中查看图像：**
```bash
# 启动RViz
rosrun rviz rviz

# 在RViz中添加Image显示，现在可以选择传输方式：
# - 原始图像：/camera_data (Transport Hint: raw)
# - 压缩图像：/camera_data (Transport Hint: compressed)
```

### 图像传输格式

现在支持多种图像传输格式，你可以根据需要选择：

**可用的图像话题**：
```bash
# 原始图像话题（未压缩）
/camera_data                    # sensor_msgs/Image

# 压缩图像话题（JPEG压缩）
/camera_data/compressed         # sensor_msgs/CompressedImage
```

**使用不同传输方式**：
```bash
# 查看原始图像（数据量大，质量最佳）
rosrun image_view image_view image:=/camera_data

# 查看压缩图像（数据量小，传输快）
rosrun image_view image_view image:=/camera_data/compressed
```

**在RViz中的选择**：
- 添加Image Display后，在Transport Hint中可以选择：
  - `raw` - 原始图像传输
  - `compressed` - 压缩图像传输

## 故障排除

### A8 Mini 摄像头问题：
1. **连接失败**：检查摄像头IP地址是否正确，网络是否连通
2. **服务调用超时**：确保摄像头已启动并处于正常工作状态

### USB 摄像头问题：
1. **摄像头无法打开**：检查摄像头是否正确连接，尝试不同的camera_index值
2. **分辨率不支持**：调整image_width和image_height参数到摄像头支持的分辨率
3. **保存失败**：检查save_path目录是否存在且有写入权限

### 三轴双光摄像头问题：
1. **TCP连接失败**：检查摄像头IP地址和端口是否正确，网络是否连通
2. **RTSP流无法获取**：确保RTSP地址正确，网络带宽充足
3. **云台控制无响应**：检查TCP连接状态，确保设备处于可控制状态
4. **图像发布异常**：检查RTSP流是否正常，调整publish_rate参数

### 通用问题：
1. **权限问题**：确保Python脚本具有执行权限：`chmod +x scripts/*.py`
2. **不支持的摄像头类型**：检查 `camera_type` 参数是否正确，支持的类型：a8_mini, usb_camera, triaxial_dual_spectrum
3. **参数配置错误**：检查launch文件中的参数配置是否与摄像头类型匹配

## 依赖项

### A8 Mini 摄像头：
- ROS (Kinetic/Melodic/Noetic)
- Python 3
- socket (Python标准库)
- struct (Python标准库)

### USB 摄像头：
- ROS (Kinetic/Melodic/Noetic)
- Python 3
- OpenCV (cv2): `pip3 install opencv-python`

### 三轴双光摄像头：
- ROS (Kinetic/Melodic/Noetic)
- Python 3
- OpenCV (cv2): `pip3 install opencv-python`
- socket (Python标准库)
- struct (Python标准库)
- threading (Python标准库)
- cv_bridge: `sudo apt-get install ros-noetic-cv-bridge`

## 版本历史

### v2.0.0 (当前版本)
- ✅ 新增三轴双光摄像头支持
- ✅ 统一参数配置系统
- ✅ 改进的launch文件结构
- ✅ 完善的服务和话题支持
- ✅ 增强的错误处理机制

### v1.0.0
- ✅ A8 Mini摄像头完整支持
- ✅ USB摄像头基础支持
- ✅ 基础ROS服务接口

## API 参考

### 服务接口详细说明

#### 云台控制服务

**rotate_gimbal** - 云台旋转控制
```yaml
# 请求
float32 yaw_speed    # 偏航速度 (-100 到 100)
float32 pitch_speed  # 俯仰速度 (-100 到 100)

# 响应
bool success         # 操作是否成功
```

**set_angle** - 设置云台角度
```yaml
# 请求
float32 yaw_angle    # 目标偏航角度 (度)
float32 pitch_angle  # 目标俯仰角度 (度)

# 响应
bool success         # 操作是否成功
```

**get_attitude** - 获取云台姿态
```yaml
# 请求
空

# 响应
bool success              # 操作是否成功
float32 yaw               # 当前偏航角度 (度)
float32 pitch             # 当前俯仰角度 (度)
float32 roll              # 当前横滚角度 (度)
float32 yaw_velocity      # 偏航角速度 (度/秒)
float32 pitch_velocity    # 俯仰角速度 (度/秒)
float32 roll_velocity     # 横滚角速度 (度/秒)
```

#### 相机控制服务

**take_photo** - 拍照
```yaml
# 请求
空

# 响应
bool success    # 拍照是否成功
```

**manual_zoom** - 手动变焦
```yaml
# 请求
int32 direction  # 变焦方向: 1=放大, -1=缩小, 0=停止

# 响应
bool success     # 操作是否成功
```

### 话题接口详细说明

#### 图像话题

**原始图像话题**
```yaml
话题名称: /camera_data (或自定义)
消息类型: sensor_msgs/Image
描述: 未压缩的原始图像数据
```

**压缩图像话题**
```yaml
话题名称: /camera_data/compressed (或自定义/compressed)
消息类型: sensor_msgs/CompressedImage
描述: JPEG压缩的图像数据
```

#### 控制话题

**拍照控制话题**
```yaml
话题名称: /photo_mode
消息类型: std_msgs/Int8
数据含义: 1=执行拍照, 0=无动作
```

**拍照状态反馈话题**
```yaml
话题名称: /photo_state
消息类型: std_msgs/Int8
数据含义: 1=拍照完成, 0=拍照失败或无动作
```
