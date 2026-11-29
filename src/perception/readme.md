# perception：感知模块

存放感知相关功能包

## 介绍

## 功能包描述

pcl2_downsampling: 将建图节点输出的实时点云数据进行降采样，在不丧失纹理的情况下减少点云点数，方面点云数据实时传输。

### TF 说明

感知侧的默认参考坐标系是 `camera_init`，这是当前定位链和可视化链里的世界参考帧。

- 点云分割节点会把输入点云转换到 `tracking_frame`
- 细长钢条提取节点会在同一个 `tracking_frame` 下发布 `/steel_bar_info`
- 当前默认配置中的 `tracking_frame: camera_init` 与 FAST_LIO / vision_to_mavros 的坐标体系一致

如果后续改用 `odom` 或 `map` 作为世界参考系，需要保证整条 TF 链从传感器坐标系到新参考系是连通的，再同步修改这里的 `tracking_frame` 配置。

## 问题描述
