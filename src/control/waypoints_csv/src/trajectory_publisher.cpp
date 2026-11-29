#include <ros/ros.h>
#include <fstream>
#include <sstream>
#include <vector>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/Vector3.h>
#include <quadrotor_msgs/PositionCommand.h>  // 确保该msg已安装

struct TrajectoryPoint
{
    geometry_msgs::Point position;
    geometry_msgs::Vector3 velocity;
    geometry_msgs::Vector3 acceleration;
    double yaw;
    double yaw_dot;
};

std::vector<TrajectoryPoint> loadTrajectory(const std::string& filename)
{
    std::vector<TrajectoryPoint> trajectory;
    ROS_INFO("[Trajectory] Loading file: %s", filename.c_str());  // 新增路径打印
    std::ifstream file(filename);

    if (!file.is_open())
    {
        ROS_ERROR("[Trajectory] Failed to open file: %s", filename.c_str());  // 错误信息增强
        return trajectory;
    }

    std::string line;
    while (std::getline(file, line))
    {
        std::istringstream iss(line);
        TrajectoryPoint point;

        // 读取顺序: pos(3) vel(3) acc(3) yaw(1) yaw_dot(1)
        iss >> point.position.x >> point.position.y >> point.position.z >> point.velocity.x >>
            point.velocity.y >> point.velocity.z >> point.acceleration.x >> point.acceleration.y >>
            point.acceleration.z >> point.yaw >> point.yaw_dot;

        trajectory.push_back(point);
    }
    file.close();
    ROS_INFO("[Trajectory] Successfully loaded %lu points from: %s", trajectory.size(),
             filename.c_str());
    return trajectory;
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "trajectory_publisher");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");
    // 参数配置
    std::string file_path;
    private_nh.param<std::string>("trajectory_file", file_path, "trajectory.txt");
    ROS_INFO("[Trajectory] Using trajectory file: %s", file_path.c_str());  // 新增参数打印
    // 加载轨迹
    auto trajectory = loadTrajectory(file_path);
    if (trajectory.empty())
        return 1;

    // 初始化发布者
    ros::Publisher cmd_pub = nh.advertise<quadrotor_msgs::PositionCommand>("position_cmd", 10);

    ros::Rate rate(100);  // 100Hz
    size_t index = 0;

    // 在开始发布前记录起始时间
    ros::Time start_time = ros::Time::now();
    ROS_INFO("[Trajectory] Publishing STARTED at: %.6f", start_time.toSec());

    while (ros::ok() && index < trajectory.size())
    {
        quadrotor_msgs::PositionCommand cmd;

        // 添加时间戳
        cmd.header.stamp = ros::Time::now();
        cmd.header.frame_id = "world";
        cmd.trajectory_flag = quadrotor_msgs::PositionCommand::TRAJECTORY_STATUS_READY;
        // cmd.trajectory_id = traj_id_;
        // 填充消息
        const auto& pt = trajectory[index];
        cmd.position = pt.position;
        cmd.velocity = pt.velocity;
        cmd.acceleration = pt.acceleration;
        cmd.yaw = pt.yaw;
        cmd.yaw_dot = pt.yaw_dot;

        // 发布
        cmd_pub.publish(cmd);
        // 控制频率
        rate.sleep();
        ++index;
    }
    // 在发布完成后记录结束时间
    ros::Time end_time = ros::Time::now();
    ROS_INFO("[Trajectory] Publishing FINISHED at: %.6f", end_time.toSec());
    ROS_INFO("[Trajectory] Total duration: %.6f seconds", (end_time - start_time).toSec());
    ROS_WARN_COND(index >= trajectory.size(), "Trajectory playback completed");
    return 0;
}