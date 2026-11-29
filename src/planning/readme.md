# planning：规划模块

存放规划相关功能包

## 介绍

输入：

输出：

## 功能包描述

### ego_planner

#### bspline_opt

#### path_searching

#### plan_env

#### plan_manage

#### traj_utils

### move_base

#### move_base_config功能包

move_base相关的启动文件和配置文件的功能包

依赖：ros-noetic-move-base，ros-noetic-teb-local-planner

### loop_planner

订阅 `pointcloud_detection` 输出的 `/steel_bar_info` 和 `/Odometry`，
根据钢条中心、方向、长度和当前位姿生成平滑 Bezier 路径，并发布到 `nav_msgs/Path` 话题供后续执行。

默认情况下，这条路径会在 `camera_init` 坐标系下生成，因为感知侧的 `tracking_frame` 也使用同一个世界参考帧。这样可以让感知、规划和可视化沿着同一棵 TF 树工作。

如果你希望路径改在 `odom` 或 `map` 下发布，需要同时调整感知节点的 `tracking_frame`、规划节点的 `path_frame_id`，并确保对应的 TF 链已经连通。

### cluster_box_waypoint_planner

订阅 `pointcloud_segmentation` 中的 `/cluster_boxes`，再订阅用户通过 `rostopic pub` 发布的目标 id，
找到对应识别框中心后发布 `geometry_msgs/PoseStamped` 到 `/waypoint_cmd`。

输出航路点的 `x`、`y` 来自识别框中心，`z` 来自 `config/params.yaml`。
配合 `position_ctrl/waypoint_navigator_loop.cpp` 使用时，将 `waypoint_input_mode` 设为 `cli_pose` 即可接收该航路点。

## 问题总结

1、发布了相应的单线雷达数据但是局部代价地图一直为空？

解决方法：move_base局部代价地图问题，是因为在坐标变换后，单线激光高度上超出了局部代价地图的限制，导致局部代价地图没有将激光数据添加进去。代价地图范围大概是0.01-0.35区间，好像最大不能超过0.5。因此在坐标变换时保证单线激光z轴高度在此区间内，局部代价地图便不会有问题。另外就是要调整局部代价地图对障碍物的探测距离参数，那个参数决定了局部代价地图是否将障碍物纳入膨胀范围。
