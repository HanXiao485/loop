# loop_planner

本功能包现在包含两个规划节点：

- `loop_planner_base`：沿用原来的检测框规划逻辑，订阅 `/cluster_boxes`
- `loop_planner`：新增的钢条规划节点，订阅 `/steel_bar_info`，以无人机当前位置为起点，以钢条顶点为末端，构造起点切向与 UAV 机体系 `+X` 对齐、终点切向与钢条主轴反方向对齐的三次曲线路径

## `loop_planner`

本节点订阅：

- `/steel_bar_info`（`pointcloud_detection/SteelBarInfoArray`）
- `/Odometry`（`nav_msgs/Odometry`）

它会从钢条检测节点发布的结构化信息中提取钢条中心、方向、长度和端点，选择钢条顶点作为路径末端，并生成满足两端切向约束的三次 Bezier 轨迹。

默认规划参考系为 `camera_init`，这与当前感知侧的 `tracking_frame` 保持一致。这样钢条检测结果、里程计和规划路径都能落在同一棵 TF 树上。

## 输出

- 默认路径基础话题为 `/loop_planner_path`
- 当 `publish_all_paths: true` 时，每个钢条都会发布一条独立路径，话题名为 `/loop_planner_path_<marker_id>`
- 当 `publish_all_paths: false` 时，只发布距离无人机最近的钢条路径
- 若开启 `publish_debug_marker: true`，会额外发布目标点和曲线可视化标记

## 说明

- 节点使用最新的 `/Odometry` 作为规划起点。
- 钢条目标来自 `/steel_bar_info` 中的结构化字段，不再依赖 marker 话题。
- 起点切向方向来自无人机当前位置的朝向，其 `+X` 轴会作为路径起始切向。
- 终点切向方向取钢条主轴的反方向，也就是朝向 `Z-` 进入钢条顶端。
- 钢条终点默认选择更高的顶点，可通过 `goal_endpoint_mode` 改为 `nearest`。
- 如果输入坐标系与规划坐标系不同，节点会使用 TF2 做坐标转换。
- `path_frame_id` 默认配置为 `camera_init`，与当前感知和定位链路保持一致；如需改成 `odom` 或 `map`，请同步检查 TF 链。
- `sample_count` 控制输出路径的采样点数量。
- `start_tangent_length_ratio` / `start_tangent_length_max` 控制起点切向控制点距离。
- `end_tangent_length_ratio` / `end_tangent_length_max` 控制终点切向控制点距离。
- `publish_all_paths` 控制是输出全部钢条还是只输出最近钢条。
- `max_goal_count` 限制多目标模式下最多发布多少条路径。

## 启动

```bash
source /opt/ros/noetic/setup.bash
cd /home/han/loop
catkin_make
source devel/setup.bash
roslaunch loop_planner loop_planner.launch
```
