# pointcloud_detection

基于圆柱网格思想的 Livox 点云实时分割节点。

## 输入
- `/cloud_registered`，类型 `sensor_msgs/PointCloud2`

## 输出
- 默认发布 `/cloud_registered_segmented`，类型 `sensor_msgs/PointCloud2`
- 该输出已写入 RGB 字段，RViz 中把 PointCloud2 的 `Color Transformer` 设为 `RGB8` 即可看到不同类别颜色

## 细长钢条提取
- 新增节点 `pointcloud_steel_bar`，默认订阅 `/cloud_registered_segmented`
- 默认发布 `/steel_bar_cloud`、`/steel_bar_markers`、`/steel_bar_info`
- 该节点会对上游分割结果再次做欧式聚类，并用 PCA 长宽比筛选细长结构

## TF 说明
- 默认 `tracking_frame` 为 `camera_init`
- 分割与钢条提取节点都会把输入点云统一到这个坐标系下再处理
- `/steel_bar_info` 的 `header.frame_id` 也会保持为这个坐标系，方便下游规划节点直接使用
- 这个配置与当前 FAST_LIO / vision_to_mavros 的 TF 树一致；如果你切换到 `odom` 或 `map`，需要同步修改这里的 `tracking_frame` 并保证 TF 链连通

## 启动
```bash
source /opt/ros/noetic/setup.bash
cd /home/han/loop
catkin_make
source devel/setup.bash
roslaunch pointcloud_detection detection.launch
```

## RViz 查看
1. 添加 `PointCloud2` 显示，话题选择 `/cloud_registered_segmented`
2. 将 `Color Transformer` 改为 `RGB8`

## 发布类别选择
- 使用 `publish_labels` 控制 `/cloud_registered_segmented` 中保留哪些 label
- 可选值：`ground`, `noise`, `unknown_obstacle`, `obstacle`, `unknown`
- 例如只保留非地面点：`publish_labels: [noise, unknown_obstacle, obstacle]`
