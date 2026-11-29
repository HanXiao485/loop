功能包名：pointcloud2_downsampling
功能包描述：将建图节点输出的实时点云数据进行降采样，在不丧失纹理的情况下减少点云点数，方面点云数据实时传输。
输入：
话题名：/pointcloud2
建图节点输出的实时点云
输出：
话题名：/pointcloud2_downsampling
降采样后的实时点云数据
提供参数配置文件，能够配置降采样的程度，以适配不同传输带宽；能够配置输出频率。

文件说明：
/config/config.yaml:配置文件（设置话题名称、降采样等级、输出频率）
/launch/pointcloud2_downsampling.launch:启动文件
/src/pointcloud2_downsampling.cpp:主函数文件
使用说明：
在正常启动fastlio的情况下启动该功能包，启动命令为：
source devel/setup.bash
roslaunch pointcloud2_downsampling downsampling.launch