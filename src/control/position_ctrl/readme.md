功能包名：demo
功能包描述：接收waypointslist航线，位置控制飞机，实现自动飞行

使用说明：

版本：v1.2.0
实现两个话题控制模式，修复接管后初始化问题，添加launch文件
启动命令：
roslaunch position_ctrl waypoint_navigator.launch
参数说明：
is_land：完成航线后是否降落，设置为1会自动降落，设置为0不会自动降落
control_mode：控制话题模式选择，设置为0使用/mavros/setpoint_position/local话题，设置为1使用/mavros/setpoint_raw/local话题

版本：v1.1.0
实现接收rviz插件航点进行位置控制
启动命令：
rosrun position_ctrl waypoint_navigator
启动完成后七通道切换自主和手动，切换到自主后，rviz插件发送航点即可。

版本：v1.0.0
当前基础测试版本，功能还未完善，后续会继续完善。
提供了两个基础demo
启动命令：
rosrun demo demo.py
