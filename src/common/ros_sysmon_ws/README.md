# ROS 系统资源监控工作空间

这是一个 ROS 工作空间，包含系统资源监控功能，用于实时监控 CPU 使用率、频率以及内存使用情况，并集成 MAVROS 飞行模式信息。

## 功能特性

- **CPU 监控**：
  - 总体 CPU 使用率（百分比）
  - 每个核心的 CPU 使用率（最多支持 8 核）
  - CPU 总体平均频率（MHz）
  - 每个核心的 CPU 频率（MHz）

- **内存监控**：
  - 总体内存使用率（百分比）

- **飞行模式集成**：
  - 自动订阅 `/mavros/state` 话题获取当前飞行模式
  - 将飞行模式转换为数字编码（1-16）

## 系统要求

- ROS (推荐 Melodic 或 Noetic)
- Python 3
- catkin 构建工具
- MAVROS (用于获取飞行模式信息，可选)

## 依赖项

### ROS 依赖
- `rospy`
- `std_msgs`
- `message_generation`
- `message_runtime`
- `mavros_msgs` (用于飞行模式获取)

### 系统依赖
- Linux 系统（需要 `/proc/stat`、`/proc/cpuinfo`、`/proc/meminfo` 文件系统）

## 安装步骤

### 1. 克隆或复制工作空间

```bash
cd ~/your_workspace_dir
# 假设您已经有了 ros_sysmon_ws 目录
```

### 2. 构建工作空间

```bash
cd ~/wenbo/ros_sysmon_ws
catkin_make
```

或使用 `catkin build`（如果使用 catkin_tools）：

```bash
cd ~/wenbo/ros_sysmon_ws
catkin build
```

### 3. 设置环境变量

```bash
source devel/setup.bash
```

为了永久设置，可以将上述命令添加到 `~/.bashrc` 文件中：

```bash
echo "source ~/wenbo/ros_sysmon_ws/devel/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

## 使用方法

### 启动 ROS 核心

首先确保 ROS 核心正在运行：

```bash
roscore
```

### 运行 CPU 状态发布节点

在另一个终端中：

```bash
cd ~/wenbo/ros_sysmon_ws
source devel/setup.bash
rosrun sys_resource_monitor cpu_status_publisher.py
```

### 查看发布的话题

可以使用以下命令查看发布的 CPU 状态信息：

```bash
# 查看话题列表
rostopic list

# 查看话题内容
rostopic echo /cpu_status

# 查看话题频率
rostopic hz /cpu_status

# 查看话题类型和信息
rostopic info /cpu_status
```

## 消息格式

### CpuStatus 消息

发布在 `/cpu_status` 话题上的消息类型为 `sys_resource_monitor/CpuStatus`，包含以下字段：

| 字段名 | 类型 | 说明 |
|--------|------|------|
| `cpu_total_usage_percent` | `float32` | CPU 总体使用率（0-100%） |
| `cpu_total_frequency_mhz` | `float32` | CPU 总体平均频率（MHz） |
| `mem_total_usage_percent` | `float32` | 内存总体使用率（0-100%） |
| `cpu_core_usage_percent` | `float32[8]` | 每个核心的 CPU 使用率数组（最多 8 核） |
| `cpu_core_frequency_mhz` | `float32[8]` | 每个核心的 CPU 频率数组（MHz，最多 8 核） |
| `mode` | `uint8` | 当前飞行模式数字编码（见下方说明） |

### 飞行模式编码

`mode` 字段对应的飞行模式编码如下：

| 编码 | 模式 | 说明 |
|------|------|------|
| 0 | - | 未知或无效模式 |
| 1 | MANUAL | 手动模式 |
| 2 | ALTCTL | 高度控制模式 |
| 3 | POSCTL | 位置控制模式 |
| 4 | OFFBOARD | 板外模式 |
| 5 | STABILIZED | 自稳模式 |
| 6 | RATTITUDE | 半自稳模式 |
| 7 | AUTO.MISSION | 任务模式 |
| 8 | AUTO.LOITER | 悬停模式 |
| 9 | AUTO.RTL | 返航模式 |
| 10 | AUTO.LAND | 降落模式 |
| 11 | AUTO.RTGS | - |
| 12 | AUTO.READY | 就绪模式 |
| 13 | AUTO.TAKEOFF | 起飞模式 |
| 14 | AUTO.FOLLOW_TARGET | 跟随模式 |
| 15 | AUTO.PRECLAND | 精准降落模式 |
| 16 | ACRO | 特技模式 |

**注意**：如果未运行 MAVROS 或无法获取飞行模式信息，`mode` 字段将保持为 0。

## 订阅的话题

- `/mavros/state` (mavros_msgs/State)：用于获取当前飞行模式

## 发布的话题

- `/cpu_status` (sys_resource_monitor/CpuStatus)：CPU 和内存状态信息，发布频率为 10 Hz

## 配置参数

在 `cpu_status_publisher.py` 文件中可以修改以下参数：

- `PUBLISH_RATE_HZ`：发布频率（默认：10.0 Hz）
- `EXPECTED_CORES`：期望的核心数量（默认：8）

## 使用示例

### 示例 1：使用 Python 订阅话题

```python
#!/usr/bin/env python3
import rospy
from sys_resource_monitor.msg import CpuStatus

def cpu_status_callback(msg):
    print(f"CPU 使用率: {msg.cpu_total_usage_percent:.2f}%")
    print(f"内存使用率: {msg.mem_total_usage_percent:.2f}%")
    print(f"CPU 频率: {msg.cpu_total_frequency_mhz:.2f} MHz")
    print(f"飞行模式: {msg.mode}")
    for i, usage in enumerate(msg.cpu_core_usage_percent):
        if usage > 0:
            print(f"  核心 {i}: {usage:.2f}% @ {msg.cpu_core_frequency_mhz[i]:.2f} MHz")

def main():
    rospy.init_node('cpu_status_subscriber')
    rospy.Subscriber('/cpu_status', CpuStatus, cpu_status_callback)
    rospy.spin()

if __name__ == '__main__':
    main()
```

### 示例 2：使用命令行查看数据

```bash
# 实时查看消息
rostopic echo /cpu_status

# 以 JSON 格式输出
rostopic echo /cpu_status -n 1 | python3 -m json.tool

# 仅查看特定字段
rostopic echo /cpu_status -n 1 | grep cpu_total_usage_percent
```

## 故障排除

### 问题 1：无法读取 CPU 信息

**症状**：节点启动但没有数据或警告信息

**解决**：确保系统有 `/proc/stat` 和 `/proc/cpuinfo` 文件，这在 Linux 系统中应该自动存在。

### 问题 2：飞行模式始终为 0

**症状**：`mode` 字段始终显示为 0

**解决**：
- 确保 MAVROS 正在运行
- 检查 `/mavros/state` 话题是否有数据：`rostopic echo /mavros/state`
- 如果不需要飞行模式信息，可以忽略此字段

### 问题 3：编译错误

**症状**：`catkin_make` 失败

**解决**：
- 确保所有依赖项已安装：`sudo apt-get install ros-<distro>-mavros-msgs`
- 清理并重新构建：`cd ~/wenbo/ros_sysmon_ws && rm -rf build devel && catkin_make`

## 文件结构

```
ros_sysmon_ws/
├── src/
│   └── sys_resource_monitor/
│       ├── CMakeLists.txt          # 构建配置
│       ├── package.xml             # 包元数据
│       ├── msg/
│       │   └── CpuStatus.msg       # 消息定义
│       └── src/
│           └── cpu_status_publisher.py  # 主程序
├── build/                          # 构建目录
├── devel/                          # 开发目录
└── README.md                       # 本文档
```
