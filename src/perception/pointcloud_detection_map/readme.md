# pointcloud_detection_map

该包直接读取静态点云地图 `/home/nv/ROS1/ifc_plus/src/localization/FAST_LIO_LOCALIZATION/PCD/map0625.pcd`，在 `map` 坐标系下检测近似竖直的钢条，并发布：

- `/steel_bar_info`：结构化钢条坐标信息
- `/steel_bar_markers`：RViz 中的线段、端点球和包围框
- `/steel_bar_cloud`：钢条候选点云，便于调试

## 启动

启动钢条检测：

```bash
roslaunch pointcloud_detection_map detection_map.launch
```

节点会在启动时处理一次地图并锁存发布结果，不做实时识别。该包不会主动启动 RViz。`fast_lio_localization` 自带的 RViz 配置已增加 `/steel_bar_markers` 显示；如果你已经打开该 RViz，启动检测节点后即可看到结果。