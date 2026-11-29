# topic_csv

一个用于将 ROS 话题数据实时录制为 CSV 文件的功能包。

## 目录结构

```
topic_csv/
├── CMakeLists.txt          # CMake 构建配置
├── package.xml             # 功能包清单
├── README.md              # 本文档
├── config/
│   └── topics.yaml        # 话题配置文件
├── launch/
│   └── topic_csv.launch   # 启动文件
└── scripts/
    └── topic_recorder.py  # 主录制脚本
```

## 依赖项

- rospy
- std_msgs
- geometry_msgs
- sensor_msgs
- nav_msgs
- Python 3.x
- csv (Python 标准库)

## 安装

1. 将本功能包放置在 catkin 工作空间的 `src` 目录下
2. 编译工作空间：

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

### 话题配置文件

编辑 `config/topics.yaml` 文件来配置需要录制的话题：

```yaml
topics:
  # 话题名称和消息类型
  - name: "/test/robot_status"
    type: "topic_csv_test/RobotStatus"
  
  - name: "/test/sensor_data"
    type: "topic_csv_test/SensorData"
  
  # 标准消息类型示例
  - name: "/odom"
    type: "nav_msgs/Odometry"
  
  - name: "/imu/data"
    type: "sensor_msgs/Imu"
```

**配置说明：**
- `name`: ROS 话题的完整名称（必需）
- `type`: 消息类型，格式为 `package_name/MessageType`（必需）

## 使用方法

### 方法 1: 使用 launch 文件启动（推荐）

```bash
roslaunch topic_csv topic_csv.launch
```

使用自定义配置文件：

```bash
roslaunch topic_csv topic_csv.launch config_file:=/path/to/your/topics.yaml
```

### 方法 2: 直接运行脚本

```bash
rosrun topic_csv topic_recorder.py _topics:="[{name: '/odom', type: 'nav_msgs/Odometry'}]"
```

## 输出说明

### 数据存储位置

CSV 文件默认保存在：`~/data/log/YYYYMMDD_HHMMSS/`

例如：`~/data/log/20251028_143025/`

### CSV 文件命名规则

话题名称会转换为文件名，例如：
- `/mavros/setpoint_position/local` → `mavros_setpoint_position_local.csv`
- `/odom` → `odom.csv`

### CSV 文件格式

每个 CSV 文件包含：
1. **表头行**：包含 `timestamp` 和消息的所有字段
2. **数据行**：每接收到一条消息，写入一行数据

**示例 CSV 内容：**

```csv
timestamp,header_seq,header_stamp_secs,header_stamp_nsecs,header_frame_id,pose_position_x,pose_position_y,pose_position_z,...
1698485425.123456,0,1698485425,123456000,map,1.234,2.345,3.456,...
1698485425.223456,1,1698485425,223456000,map,1.235,2.346,3.457,...
```

## 数据处理特性

### 消息扁平化

录制器会自动将嵌套的 ROS 消息结构扁平化为单层字典：

**原始消息结构：**
```
PoseStamped
├── header
│   ├── seq
│   ├── stamp
│   └── frame_id
└── pose
    ├── position
    │   ├── x
    │   ├── y
    │   └── z
    └── orientation
        ├── x
        ├── y
        ├── z
        └── w
```

**扁平化后的 CSV 列：**
```
timestamp, header_seq, header_stamp_secs, header_stamp_nsecs, header_frame_id,
pose_position_x, pose_position_y, pose_position_z,
pose_orientation_x, pose_orientation_y, pose_orientation_z, pose_orientation_w
```

### 数组处理

数组类型的字段会展开为多个列：
- `values: [1, 2, 3]` → `values_0, values_1, values_2`

## 工作原理

1. **初始化**：从 ROS 参数服务器读取话题配置
2. **创建目录**：在 `~/data/log/` 下创建带时间戳的目录
3. **订阅话题**：动态导入消息类型并订阅配置的话题
4. **数据处理**：
   - 接收消息并转换为扁平化字典
   - 添加 ROS 时间戳
   - 首次接收时写入 CSV 表头
   - 将数据写入对应的 CSV 文件
5. **清理**：节点关闭时自动关闭所有 CSV 文件

## 注意事项

1. **磁盘空间**：高频率话题会产生大量数据，注意磁盘空间
2. **线程安全**：每个话题的写入操作都有独立的锁保护
3. **消息类型**：确保配置的消息类型在系统中可用
4. **权限**：确保有权限在 `~/data/log/` 目录下创建文件

## 故障排除

### 问题：无法创建日志目录

**解决方案**：
```bash
mkdir -p ~/data/log
chmod 755 ~/data/log
```

### 问题：找不到消息类型

**解决方案**：
- 确认消息类型拼写正确
- 确认相关功能包已编译并 source
- 检查 `package.xml` 中是否添加了相应依赖

### 问题：CSV 文件为空

**解决方案**：
- 检查话题是否有数据发布：`rostopic echo /topic_name`
- 检查话题名称是否正确：`rostopic list`
- 查看节点日志：`rosnode info topic_csv_recorder`
