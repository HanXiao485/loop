# waypointslist_publisher

本功能包监听用户选择的聚类 id，订阅 `loop_planner` 为该 id 发布的 `/bspline_path_<id>` 路径，并将该路径重新采样后发布为 `mavros_msgs/WaypointList`。与此同时，节点还会额外发布一份 `nav_msgs/Path`，方便在 RViz 中检查航路点分布。

## 订阅

- 默认 `selected_id_topic`：`/selected_cluster_id`（`std_msgs/Int32`）
- 默认 `path_topic`：`/bspline_path`，节点会在收到选中 id 后订阅 `/bspline_path_<id>`（`nav_msgs/Path`）

## 发布

- 默认 `waypoint_topic`：`/waypointslist`（`mavros_msgs/WaypointList`，锁存发布）
- 默认 `waypoint_viz_topic`：`/waypointslist_viz`（`nav_msgs/Path`，锁存发布，可在 RViz 中直接显示）

## 主要行为

- 当收到选中 id（`selected_id_topic`）后，节点会自动订阅对应的 `/bspline_path_<id>` 路径。
- 订阅到路径后，节点会按 `sample_count` 对路径做等距重采样，并把结果发布到 `waypoint_topic`。
- 重新采样得到的轨迹会同时发布到 `waypoint_viz_topic`，可直接在 RViz 中以 Path 显示检查。
- 采样时可选地把路径变换到 `output_frame_id` 指定的坐标系；若为空则使用原始路径坐标系。
- 生成的 `Waypoint` 使用本地航点编码（`frame=31`），yaw 存于 `param4`，并按采样顺序填充 `x_lat`/`y_long`/`z_alt`。
- 参数 `publish_only_once_per_id` 控制同一个 id 是否只发布一次（true）或每次重新接收到路径时都发布（false）。

## 常用参数（详见 `config/params.yaml`）

- `selected_id_topic`：接收选中 id 的话题，默认 `/selected_cluster_id`。
- `path_topic`：`loop_planner` 的路径基础话题，默认 `/bspline_path`；实际订阅会自动附加 `_id` 后缀。
- `waypoint_topic`：发布的航点列表话题，默认 `/waypointslist`。
- `waypoint_viz_topic`：用于 RViz 可视化检查的航路点路径话题，默认 `/waypointslist_viz`。
- `output_frame_id`：可选的输出坐标系；为空时保留聚类标记的坐标系。
- `sample_count`：对选中路径重新采样时的采样点数量（至少 2）。
- `publish_only_once_per_id`：是否对同一 id 仅发布一次（布尔）。
- `tf_timeout`：TF 变换超时（秒）。

## 启动示例

```bash
source /opt/ros/noetic/setup.bash
cd /home/han/loop
catkin_make
source devel/setup.bash
roslaunch waypointslist_publisher waypointslist_publisher.launch
```

## 交互示例

选定 id（例如 3）：

```bash
rostopic pub /selected_cluster_id std_msgs/Int32 "data: 3" -1
```

发布后，节点会自动订阅 `/bspline_path_3`，把这条路径重采样后发布为 `waypoint_topic` 的 `mavros_msgs/WaypointList`，同时会在 `waypoint_viz_topic` 额外发布一份 `nav_msgs/Path`，便于在 RViz 中检查航路点分布、顺序和朝向。
