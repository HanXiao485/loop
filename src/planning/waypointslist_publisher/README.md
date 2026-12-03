# waypointslist_publisher

本功能包监听用户选择的聚类 id，在路径的原始规划坐标系内按弧长等距采样，发布 `mavros_msgs/WaypointList` 和用于 RViz 的 `nav_msgs/Path`。本节点不进行 RTK/LIO 对齐，不查询 TF，也不依赖 `/lio_map_align/ready`；控制时的反馈和目标坐标转换由 `waypoint_navigator_loop` 负责。

## 订阅

- 默认 `selected_id_topic`：`/selected_cluster_id`（`std_msgs/Int32`）
- launch 加载的 `path_topic`：`/loop_planner_path`，收到选中 id 后订阅 `/loop_planner_path_<id>`（`nav_msgs/Path`）。不加载配置直接运行可执行文件时，代码回退值是 `/bspline_path`。

## 发布

- 默认 `waypoint_topic`：`/waypointslist`（`mavros_msgs/WaypointList`，锁存发布）
- 默认 `waypoint_viz_topic`：`/waypointslist_viz`（`nav_msgs/Path`，锁存发布，可在 RViz 中直接显示）

## 主要行为

- 当收到非负选中 id（`selected_id_topic`）后，节点订阅 `path_topic + "_" + id`，同 id 再次选择时可以直接发布已有缓存。
- 订阅到路径后，节点会按 `sample_count` 对路径做等距重采样，并把结果发布到 `waypoint_topic`。
- 重新采样得到的轨迹会同时发布到 `waypoint_viz_topic`，可直接在 RViz 中以 Path 显示检查。
- `Path.header.frame_id` 必须非空；空的 pose frame 继承路径 frame，非空且不同的 pose frame 会导致整条路径被拒绝。空路径、非有限坐标和溢出的累计长度也会被拒绝。
- `output_frame_id` 默认空，保留输入 frame；非空时仅用于检查输入 frame 是否一致，不做转换或重新标记。默认导航器的 `planning_frame` 是 `camera_init`，发布端输入应与之保持一致。
- 生成的 `Waypoint` 使用本地航点编码（`frame=31`），yaw 存于 `param4`，并按采样顺序填充 `x_lat`/`y_long`/`z_alt`。
- `publish_only_once_per_id=true` 表示每次选择事件只成功发布一次，后续路径仍会缓存；重新选择同 id 可以再次发布。`false` 时每次有效路径回调都发布，不需要重新选择。
- 有效零长度路径生成重复位置采样；静态几何缓存不因旧时间戳失效。可视化消息使用当前发布时间和原始规划 frame。

`WaypointList` 没有 Header，也不携带选中 id；列表中的 XYZ 和 `param4` yaw 必须按双方约定的规划坐标系解释。`Waypoint.frame=31` 是本项目业务编码，不是 TF frame。控制端每次健康状态下的选择只授权接收一次列表，默认 3 秒内有效；连续发布不会自动重置已接收任务。接口无法证明延迟列表属于哪个选择事件，完整来源关联需要将来更改消息协议。

## 常用参数（详见 `config/params.yaml`）

- `selected_id_topic`：接收选中 id 的话题，默认 `/selected_cluster_id`。
- `path_topic`：launch 配置为 `/loop_planner_path`；实际订阅会自动附加 `_id` 后缀。
- `waypoint_topic`：发布的航点列表话题，默认 `/waypointslist`。
- `waypoint_viz_topic`：用于 RViz 可视化检查的航路点路径话题，默认 `/waypointslist_viz`。
- `output_frame_id`：可选的预期输入 frame；默认空，不执行坐标转换。
- `sample_count`：默认 3，运行时限制在 `[2,10000]`。
- `publish_only_once_per_id`：是否对同一 id 仅发布一次（布尔）。

旧配置中的 `tf_timeout` 和 `require_alignment_ready` 已移除，不影响本节点行为。

## 启动示例

```bash
source /opt/ros/noetic/setup.bash
cd /home/nv/ROS1/ifc_plus
cmake --build build --target waypointslist_publisher -j2
source devel/setup.bash
roslaunch waypointslist_publisher waypointslist_publisher.launch
```

## 交互示例

选定 id（例如 3）：

```bash
rostopic pub /selected_cluster_id std_msgs/Int32 "data: 3" -1
```

按上述 launch 启动后，节点订阅 `/loop_planner_path_3`。发布的列表与可视化都保留原始规划坐标，不受当前对齐 TF 变化影响。

完整离线测试和验收结果见 [控制端验收报告](../../control/position_ctrl/doc/waypoint_navigator_loop_tf.md)。测试使用独立本机 ROS master 和虚拟 MAVROS 服务；测试脚本和运行产物按仓库忽略规则保留在本地，不随分支发布。
