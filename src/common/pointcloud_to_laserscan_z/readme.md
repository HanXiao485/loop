功能包名：pointcloud_to_laserscan_z

功能包描述：实现订阅里程计和点云数据，根据里程计z轴高度，动态将设置区域三维点云转换为二维点云；将三维点云转化为局部动态地图

文件说明：

pointcloud_to_laserscan_z.launch:启动文件，内涵配置参数

pointcloud_to_laserscan_z_config.launch:启动文件，加载外部config.yaml配置文件

config.yaml:配置文件，配置参数

pointcloud_to_map.launch:启动文件，点云生成二维动态map

使用说明：

roslaunch pointcloud_to_laserscan_z pointcloud_to_laserscan_z.launch

roslaunch pointcloud_to_laserscan_z pointcloud_to_map.launch

更新说明：

v1.1.0

添加局部动态地图的生成代码，三维点云直接生成动态实时的二维动态map，用来避障

启动方式：

roslaunch pointcloud_to_laserscan_z pointcloud_to_map.launch

v1.0.0

完成三维点云到二维点云的转换，根据实时的z轴高度动态调整转换范围

启动方式：

roslaunch pointcloud_to_laserscan_z pointcloud_to_laserscan_z.launch
