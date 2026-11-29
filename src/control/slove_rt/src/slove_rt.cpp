#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <math.h>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <nav_msgs/Path.h>
#include <std_msgs/Float64.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>
#include <sensor_msgs/NavSatFix.h>
// 1.实时计算tf转换关系
// 2.发布100hz的tf变换
// 3.发布解算状态
// 4.结算距离需要参数可更改
// 5.给出测试输出

Eigen::Matrix<double, 2, Eigen::Dynamic> path_gps(2, 50);
Eigen::Matrix<double, 2, Eigen::Dynamic> path_odom(2, 50);

Eigen::Matrix3d rt;
bool rt_calculated = false;  // 添加一个标志位，用于判断是否已经计算过rt

ros::Publisher path_pub;  // 添加一个发布者，用于发布路径
nav_msgs::Path path_msg;

struct my_pose
{
    double latitude;
    double longitude;
    double altitude;
};
double rad(double d)
{
    return d * 3.1415926 / 180.0;
}
static double EARTH_RADIUS = 6378.137;
ros::Publisher state_pub_, pose_pub_, goal_1_pub_, goal_2_pub_;
nav_msgs::Path ros_path_;
bool init;
my_pose init_pose;
double angle = 0.0;
ros::Subscriber heading_sub, pose_sub, first_goal_sub;

Eigen::Vector3d goal_1_position;  // 定义一个全局容器存储goal_1的位置
bool goal_1_received = false;     // 标志位，用于判断是否接收到goal_1
bool goal_2_publish = true;       // 标志位，用于判断是否接收到goal_1

void headingCallback(const std_msgs::Float64ConstPtr& compass_msg_ptr)
{
    angle = compass_msg_ptr->data;  // 从话题中获取角度数据
    // ROS_INFO("angle:%f", angle);
    // 获取一次角度值后取消订阅
    heading_sub.shutdown();
}

void gps_to_enu_Callback(
    const sensor_msgs::NavSatFixConstPtr& gps_msg_ptr)  //将经纬度转化为平面坐标系
{
    double radLat1, radLat2, radLong1, radLong2, delta_lat, delta_long, x, y;
    radLat1 = rad(init_pose.latitude);
    radLong1 = rad(init_pose.longitude);
    radLat2 = rad(gps_msg_ptr->latitude);
    radLong2 = rad(gps_msg_ptr->longitude);
    delta_long = 0;
    delta_lat = radLat2 - radLat1;
    if (delta_lat > 0)
        y = 2 * asin(sqrt(pow(sin(delta_lat / 2), 2) +
                          cos(radLat1) * cos(radLat2) * pow(sin(delta_long / 2), 2)));
    else
        y = -2 * asin(sqrt(pow(sin(delta_lat / 2), 2) +
                           cos(radLat1) * cos(radLat2) * pow(sin(delta_long / 2), 2)));

    y = y * EARTH_RADIUS * 1000;
    delta_lat = 0;
    delta_long = radLong2 - radLong1;
    if (delta_long > 0)
        x = 2 * asin(sqrt(pow(sin(delta_lat / 2), 2) +
                          cos(radLat2) * cos(radLat2) * pow(sin(delta_long / 2), 2)));
    else
        x = -2 * asin(sqrt(pow(sin(delta_lat / 2), 2) +
                           cos(radLat2) * cos(radLat2) * pow(sin(delta_long / 2), 2)));
    x = x * EARTH_RADIUS * 1000;

    double z = gps_msg_ptr->altitude - init_pose.altitude;
    ros_path_.header.frame_id = "odom";
    ros_path_.header.stamp = ros::Time::now();

    geometry_msgs::PoseStamped pose;
    pose.header = ros_path_.header;

    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.position.z = z;

    tf::Quaternion q;
    q.setRPY(0, 0, (angle - 90) * M_PI / 180);
    tf::Transform transform;
    transform.setRotation(q);

    tf::Vector3 point(x, y, z);
    tf::Vector3 rotated_point = transform * point;

    pose.pose.position.x = rotated_point.getX();
    pose.pose.position.y = rotated_point.getY();
    pose.pose.position.z = rotated_point.getZ();

    ros_path_.poses.push_back(pose);
    ROS_INFO_STREAM_ONCE("enu_pub!!!!");

    state_pub_.publish(ros_path_);
    pose_pub_.publish(pose);
}

void slove_rt_callback(const geometry_msgs::PoseStampedConstPtr& msg1,
                       const nav_msgs::OdometryConstPtr& msg2)  //求解最优rt
{
    static int index = 0;  // 用于记录路径矩阵中的位置
    if (index < 50)
    {  // 确保路径矩阵不会溢出
        if (index == 0)
        {  // 如果是第一帧，直接添加到路径矩阵中
            path_gps.col(index) << msg1->pose.position.x, msg1->pose.position.y;
            path_odom.col(index) << msg2->pose.pose.position.x, msg2->pose.pose.position.y;
            index++;
            ROS_INFO("point_join: %d", index);
        }
        else
        {  // 计算与路径矩阵中最后一个位置的欧式距离
            double distance_gps = sqrt(pow(msg1->pose.position.x - path_gps(0, index - 1), 2) +
                                       pow(msg1->pose.position.y - path_gps(1, index - 1), 2));
            double distance_odom =
                sqrt(pow(msg2->pose.pose.position.x - path_odom(0, index - 1), 2) +
                     pow(msg2->pose.pose.position.y - path_odom(1, index - 1), 2));
            if (distance_gps > 0.1 || distance_odom > 0.1)
            {  // 如果距离大于0.2米，添加到路径矩阵中
                path_gps.col(index) << msg1->pose.position.x, msg1->pose.position.y;
                path_odom.col(index) << msg2->pose.pose.position.x, msg2->pose.pose.position.y;
                index++;
                ROS_INFO("point_join: %d ", index);
            }
        }
    }
    else if (index == 50 && !rt_calculated)
    {  // 当路径矩阵添加满后且rt未计算
        // 执行umeyama算法
        rt = Eigen::umeyama(path_gps, path_odom,
                            false);  // 利用Eigen::umeyama函数计算两个path_gps到path_odom的rt
        // ROS_INFO_STREAM("RT: \n" << rt);
        rt_calculated = true;  // 设置rt已计算标志位
    }
    else if (rt_calculated)
    {  // 如果rt已经计算
        // 将msg1的位置转换到里程计坐标系下
        Eigen::Vector3d point_gps(msg1->pose.position.x, msg1->pose.position.y, 1);
        Eigen::Vector3d point_transformed = rt * point_gps;

        // 创建一个Path消息，并将转换后的点添加到Path中
        path_msg.header.stamp = ros::Time::now();
        path_msg.header.frame_id = "odom";

        geometry_msgs::PoseStamped pose_stamped;
        pose_stamped.header = path_msg.header;
        pose_stamped.pose.position.x = point_transformed(0);
        pose_stamped.pose.position.y = point_transformed(1);
        pose_stamped.pose.position.z = 0;

        path_msg.poses.push_back(pose_stamped);

        // 发布Path消息
        path_pub.publish(path_msg);
        ROS_INFO_STREAM_ONCE("path_pub");
        if (rt_calculated && goal_1_received && goal_2_publish)
        {  // 如果rt已经计算且接收到goal_1
            // 将goal_1的位置乘以rt
            Eigen::Vector3d goal_2_position = rt * goal_1_position;
            // 创建一个PoseStamped消息，并将goal_2的位置设置进去
            geometry_msgs::PoseStamped goal_2_msg;
            goal_2_msg.header.stamp = ros::Time::now();
            goal_2_msg.header.frame_id = "odom";
            goal_2_msg.pose.position.x = goal_2_position(0);
            goal_2_msg.pose.position.y = goal_2_position(1);
            // goal_2_msg.pose.position.z = goal_2_position(2);
            goal_2_msg.pose.position.z = 1.0;
            // 发布goal_2
            goal_2_pub_.publish(goal_2_msg);
            goal_2_publish = false;
            ROS_INFO_STREAM_ONCE("goal_2 published");
        }
    }
}

void first_goal_Callback(
    const sensor_msgs::NavSatFixConstPtr& gps_msg_ptr_1)  //先发布第一个不太准确的目标点
{
    // ROS_INFO("first_goal_Callback");
    double radLat1, radLat2, radLong1, radLong2, delta_lat, delta_long, x, y;
    radLat1 = rad(init_pose.latitude);
    radLong1 = rad(init_pose.longitude);
    radLat2 = rad(gps_msg_ptr_1->latitude);
    radLong2 = rad(gps_msg_ptr_1->longitude);
    delta_long = 0;
    delta_lat = radLat2 - radLat1;
    if (delta_lat > 0)
        y = 2 * asin(sqrt(pow(sin(delta_lat / 2), 2) +
                          cos(radLat1) * cos(radLat2) * pow(sin(delta_long / 2), 2)));
    else
        y = -2 * asin(sqrt(pow(sin(delta_lat / 2), 2) +
                           cos(radLat1) * cos(radLat2) * pow(sin(delta_long / 2), 2)));

    y = y * EARTH_RADIUS * 1000;
    delta_lat = 0;
    delta_long = radLong2 - radLong1;
    if (delta_long > 0)
        x = 2 * asin(sqrt(pow(sin(delta_lat / 2), 2) +
                          cos(radLat2) * cos(radLat2) * pow(sin(delta_long / 2), 2)));
    else
        x = -2 * asin(sqrt(pow(sin(delta_lat / 2), 2) +
                           cos(radLat2) * cos(radLat2) * pow(sin(delta_long / 2), 2)));
    x = x * EARTH_RADIUS * 1000;

    double z = gps_msg_ptr_1->altitude - init_pose.altitude;
    ros_path_.header.frame_id = "odom";
    ros_path_.header.stamp = ros::Time::now();

    geometry_msgs::PoseStamped pose;
    pose.header = ros_path_.header;

    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.position.z = z;

    tf::Quaternion q;
    // ROS_INFO("angle:%f", angle);
    q.setRPY(0, 0, (angle - 90) * M_PI / 180);
    tf::Transform transform;
    transform.setRotation(q);

    tf::Vector3 point(x, y, z);
    tf::Vector3 rotated_point = transform * point;

    pose.pose.position.x = rotated_point.getX();
    pose.pose.position.y = rotated_point.getY();
    // pose.pose.position.z = rotated_point.getZ();
    pose.pose.position.z = 1.0;
    goal_1_pub_.publish(pose);
    // 在这里设置goal_1的位置
    goal_1_position(0) = rotated_point.getX();
    goal_1_position(1) = rotated_point.getY();
    // goal_1_position(2) = rotated_point.getZ();
    goal_1_position(2) = 1.0;

    goal_1_received = true;  // 设置接收到goal_1的标志位
    ROS_INFO("goal_1_pub");
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "gps_to_rviz");
    ros::NodeHandle n;
    ros::NodeHandle priv_n("~");

    heading_sub = n.subscribe("/mavros/global_position/compass_hdg", 1, headingCallback);
    first_goal_sub = n.subscribe("/qgc_setpoint", 1, first_goal_Callback);

    message_filters::Subscriber<geometry_msgs::PoseStamped> gps_sub(n, "/gps_pose", 1);
    message_filters::Subscriber<nav_msgs::Odometry> odom_sub(n, "/Odometry", 1);
    typedef message_filters::sync_policies::ApproximateTime<geometry_msgs::PoseStamped,
                                                            nav_msgs::Odometry>
        MySyncPolicy;
    message_filters::Synchronizer<MySyncPolicy> sync(MySyncPolicy(10), gps_sub, odom_sub);
    sync.registerCallback(boost::bind(&slove_rt_callback, _1, _2));

    pose_sub = n.subscribe("/mavros/global_position/global", 10,
                           boost::function<void(const sensor_msgs::NavSatFixConstPtr&)>(
                               [&](const sensor_msgs::NavSatFixConstPtr& msg) {
                                   if (!init)
                                   {
                                       init_pose.latitude = msg->latitude;
                                       init_pose.longitude = msg->longitude;
                                       init_pose.altitude = msg->altitude;
                                       init = true;
                                       ROS_INFO("init_pose!");
                                   }
                                   else
                                   {
                                       gps_to_enu_Callback(msg);
                                   }
                               }));

    goal_1_pub_ = n.advertise<geometry_msgs::PoseStamped>("/move_base_simple/goal", 10);
    goal_2_pub_ = n.advertise<geometry_msgs::PoseStamped>("/move_base_simple/goal", 10);
    state_pub_ = n.advertise<nav_msgs::Path>("/gps_path", 10);
    pose_pub_ = n.advertise<geometry_msgs::PoseStamped>("/gps_pose", 10);
    path_pub = n.advertise<nav_msgs::Path>("/path_transformed", 1, true);

    ros::spin();
    return 0;
}
// 1.地面站发布目标点的消息：/setpoint。
// 2.将/setpoint结合磁罗盘数据进入gps_to_enu_Callback，给出一个goal_1。同时在飞行的途中发布/gps_pose，结合/odometry话题计算RT。
// 3.计算得到RT过后，将goal_1乘上旋转平移矩阵，得到一个goal_2,并发布goal_2，飞机在飞行过程中重规划。
