#include <ros/ros.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/Vector3.h>
#include <quadrotor_msgs/PositionCommand.h>

struct TrajectoryPoint
{
    geometry_msgs::Point position;
    geometry_msgs::Vector3 velocity;
    geometry_msgs::Vector3 acceleration;
    double yaw;
    double yaw_dot;
};

TrajectoryPoint loadSingleTrajectoryFromYaml(ros::NodeHandle& private_nh)
{
    TrajectoryPoint point;
    // 获取位置信息
    if (!private_nh.getParam("position_x", point.position.x) ||
        !private_nh.getParam("position_y", point.position.y) ||
        !private_nh.getParam("position_z", point.position.z))
    {
        ROS_ERROR("[CustomTrajectory] Failed to get position from YAML");
    }

    // 获取速度信息
    if (!private_nh.getParam("velocity_x", point.velocity.x) ||
        !private_nh.getParam("velocity_y", point.velocity.y) ||
        !private_nh.getParam("velocity_z", point.velocity.z))
    {
        ROS_ERROR("[CustomTrajectory] Failed to get velocity from YAML");
    }

    // 获取加速度信息
    if (!private_nh.getParam("acceleration_x", point.acceleration.x) ||
        !private_nh.getParam("acceleration_y", point.acceleration.y) ||
        !private_nh.getParam("acceleration_z", point.acceleration.z))
    {
        ROS_ERROR("[CustomTrajectory] Failed to get acceleration from YAML");
    }

    // 获取偏航角和偏航角速度
    if (!private_nh.getParam("yaw", point.yaw) || !private_nh.getParam("yaw_dot", point.yaw_dot))
    {
        ROS_ERROR("[CustomTrajectory] Failed to get yaw and yaw_dot from YAML");
    }

    ROS_INFO("[CustomTrajectory] Successfully loaded a single trajectory point from YAML");
    return point;
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "custom_trajectory_publisher");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");

    // 从 YAML 文件加载单个轨迹点
    TrajectoryPoint point = loadSingleTrajectoryFromYaml(private_nh);

    // 获取发送持续时间
    double duration;
    if (!private_nh.getParam("publishing_duration", duration))
    {
        ROS_ERROR("[CustomTrajectory] Failed to get publishing duration from YAML");
        return 1;
    }

    // 初始化发布者
    ros::Publisher cmd_pub = nh.advertise<quadrotor_msgs::PositionCommand>("position_cmd", 10);

    ros::Rate rate(100);  // 100Hz
    ros::Time start_time = ros::Time::now();
    ROS_INFO("[CustomTrajectory] Publishing STARTED at: %.6f", start_time.toSec());

    while (ros::ok() && (ros::Time::now() - start_time).toSec() < duration)
    {
        quadrotor_msgs::PositionCommand cmd;

        // 添加时间戳
        cmd.header.stamp = ros::Time::now();
        cmd.header.frame_id = "world";
        cmd.trajectory_flag = quadrotor_msgs::PositionCommand::TRAJECTORY_STATUS_READY;

        // 填充消息
        cmd.position = point.position;
        cmd.velocity = point.velocity;
        cmd.acceleration = point.acceleration;
        cmd.yaw = point.yaw;
        cmd.yaw_dot = point.yaw_dot;

        // 发布
        cmd_pub.publish(cmd);
        // 控制频率
        rate.sleep();
    }

    // 在发布完成后记录结束时间
    ros::Time end_time = ros::Time::now();
    ROS_INFO("[CustomTrajectory] Publishing FINISHED at: %.6f", end_time.toSec());
    ROS_INFO("[CustomTrajectory] Total duration: %.6f seconds", (end_time - start_time).toSec());
    return 0;
}
