# loop_planner_map

该功能包负责根据用户输入点，从 `/steel_bar_info` 中选择最近钢条，取其 `endpoint_upper` 作为目标终点，起点使用当前 `/Odometry` 位置，输出路径和可视化。

识别结果默认在地图坐标系（`path_frame_id`，默认 `map`）下，规划阶段会优先使用 `/map_to_odom` 将目标点转换到实时里程计坐标系后再生成路径并发布 `/waypointslist`。若 `/map_to_odom` 暂无消息，则自动使用单位变换（等价于零偏移）保证程序持续运行。

最终目标点还支持在配置文件中设置三维位置偏置，偏置会在生成路径与 `/waypointslist` 之前叠加到终点坐标上。

## 订阅

- `/steel_bar_info` (`pointcloud_detection_map/SteelBarInfoArray`)
- `/Odometry` (`nav_msgs/Odometry`)
- `/map_to_odom` (`nav_msgs/Odometry`)
- `/clicked_point` 或其他自定义 `geometry_msgs/PointStamped` 话题

## 发布

- `/loop_planner_map/path` (`nav_msgs/Path`)
- `/waypointslist` (`mavros_msgs/WaypointList`)
- `/loop_planner_map/target_endpoint_upper` (`geometry_msgs/PointStamped`)
- `/loop_planner_map/selected_steel_bar_info` (`geometry_msgs/PointStamped`)
- `/loop_planner_map/markers` (`visualization_msgs/MarkerArray`)

## 启动

```bash
source /opt/ros/noetic/setup.bash
cd /home/nv/ROS1/ifc_plus
catkin_make
source devel/setup.bash
roslaunch loop_planner_map loop_planner_map.launch
```
