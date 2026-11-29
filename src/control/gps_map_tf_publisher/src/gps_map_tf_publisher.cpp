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
#include <tf/transform_listener.h>
#include <sensor_msgs/NavSatFix.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <std_msgs/Int8.h>

std::string heading_topic;
std::string gps_topic;
std::string gps_init_pose_topic;
std::string odom_topic;
std::string gps_init_path_topic;
std::string path_transformed_topic;
std::string gps_to_map_state_topic;
std::string gps_transformed_pose_topic;
std::string odom_path_topic;
std::string source_frame;
std::string target_frame;

int init_distance = 1;

Eigen::Matrix3d rt;
bool rt_calculated = false;  // 添加一个标志位，用于判断是否已经计算过rt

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
ros::Publisher gps_init_path_pub_, gps_init_pose_pub_, state_pub_, path_transformed_pub_,
    odom_path_pub_, pose_transformed_pub_, pose_pub_;
nav_msgs::Path gps_init_path_;
nav_msgs::Path transformed_path;
nav_msgs::Path odom_path;
sensor_msgs::NavSatFix init_gps_pose;  //初始化经纬度坐标

std_msgs::Int8 state_msg;
bool init;
my_pose init_pose;
double angle = 0.0;
ros::Subscriber heading_sub, pose_sub, first_goal_sub, odom_path_sub;

bool tf_published = false;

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
    gps_init_path_.header.frame_id = "gps";
    gps_init_path_.header.stamp = ros::Time::now();

    geometry_msgs::PoseStamped pose;
    pose.header = gps_msg_ptr->header;

    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.position.z = z;

    // tf::Quaternion q;
    // q.setRPY(0, 0, (angle - 90) * M_PI / 180);
    // tf::Transform transform;
    // transform.setRotation(q);

    // tf::Vector3 point(x, y, z);
    // tf::Vector3 rotated_point = transform * point;

    // pose.pose.position.x = rotated_point.getX();
    // pose.pose.position.y = rotated_point.getY();
    // pose.pose.position.z = rotated_point.getZ();

    gps_init_path_.poses.push_back(pose);
    ROS_INFO_STREAM_ONCE("enu_pub!!!!");

    gps_init_path_pub_.publish(gps_init_path_);
    gps_init_pose_pub_.publish(pose);
    pose_pub_.publish(init_gps_pose);  //发布初始化的经纬度点
}

void slove_rt_callback(const geometry_msgs::PoseStampedConstPtr& msg1,
                       const nav_msgs::OdometryConstPtr& msg2)  //求解最优rt
{
    static std::vector<Eigen::Vector2d> path_gps;
    static std::vector<Eigen::Vector2d> path_odom;

    static int index = 0;  // 用于记录路径矩阵中的位置
    if (!rt_calculated)
    {
        state_msg.data = 1;  // 如果RT还没计算过，设为1
        state_pub_.publish(state_msg);
    }
    if (index == 0)
    {  // 如果是第一帧，直接添加到路径矩阵中
        path_gps.push_back(Eigen::Vector2d(msg1->pose.position.x, msg1->pose.position.y));
        path_odom.push_back(
            Eigen::Vector2d(msg2->pose.pose.position.x, msg2->pose.pose.position.y));
        index++;
        ROS_INFO("point_join: %d", index);
    }
    else
    {  // 计算与路径矩阵中最后一个位置的欧式距离
        double distance_gps = sqrt(pow(msg1->pose.position.x - path_gps.back()(0), 2) +
                                   pow(msg1->pose.position.y - path_gps.back()(1), 2));
        double distance_odom = sqrt(pow(msg2->pose.pose.position.x - path_odom.back()(0), 2) +
                                    pow(msg2->pose.pose.position.y - path_odom.back()(1), 2));
        if (distance_odom > 1)
        {  // 如果距离大于1米，添加到路径矩阵中
            path_gps.push_back(Eigen::Vector2d(msg1->pose.position.x, msg1->pose.position.y));
            path_odom.push_back(
                Eigen::Vector2d(msg2->pose.pose.position.x, msg2->pose.pose.position.y));
            index++;
            ROS_INFO("point_join: %d ", index);
        }
    }

    if (index >= 5)
    {
        Eigen::Matrix<double, 2, Eigen::Dynamic> path_gps_mat(2, path_gps.size());
        Eigen::Matrix<double, 2, Eigen::Dynamic> path_odom_mat(2, path_odom.size());

        for (size_t i = 0; i < path_gps.size(); ++i)
        {
            path_gps_mat.col(i) = path_gps[i];
            path_odom_mat.col(i) = path_odom[i];
        }

        rt = Eigen::umeyama(path_gps_mat, path_odom_mat, false);
        // ROS_INFO_STREAM("RT: \n" << rt);
        double yaw_angle = atan2(rt(1, 0), rt(0, 0));
        yaw_angle = yaw_angle * 180 / M_PI;
        ROS_INFO_STREAM("Yaw Angle: " << yaw_angle);
        rt_calculated = true;  // 设置rt已计算标志位
    }

    if (rt_calculated)
    {
        Eigen::Vector3d point_gps(msg1->pose.position.x, msg1->pose.position.y, 1);
        double yaw_angle = atan2(rt(1, 0), rt(0, 0));

        //创建tf发布
        static tf::TransformBroadcaster br;
        tf::Transform transformpub;
        // 设置平移部分为零
        transformpub.setOrigin(tf::Vector3(0, 0, 0));
        // 设置旋转部分，假设只有Z轴方向的旋转
        tf::Quaternion q1;
        q1.setRPY(0, 0, yaw_angle);
        transformpub.setRotation(q1);
        tf::Quaternion quat = transformpub.getRotation();
        Eigen::Quaterniond eigen_quat(quat.w(), quat.x(), quat.y(), quat.z());

        Eigen::Matrix3d rt_tf = eigen_quat.toRotationMatrix();

        Eigen::Vector3d point_transformed = rt_tf * point_gps;

        // 创建一个Path消息，并将转换后的点添加到Path中
        transformed_path.header.stamp = ros::Time::now();
        transformed_path.header.frame_id = "gps";

        geometry_msgs::PoseStamped pose_stamped;
        pose_stamped.header = transformed_path.header;
        pose_stamped.pose.position.x = point_transformed(0);
        pose_stamped.pose.position.y = point_transformed(1);
        pose_stamped.pose.position.z = msg2->pose.pose.position.z;
        pose_transformed_pub_.publish(pose_stamped);

        transformed_path.poses.push_back(pose_stamped);
        path_transformed_pub_.publish(transformed_path);
        ROS_INFO_STREAM_ONCE("path_transformed_pub_");
        state_msg.data = 2;
        state_pub_.publish(state_msg);
        tf_published = true;
    }
}

void pose_sub_callback(const sensor_msgs::NavSatFixConstPtr& msg)
{
    if (!init)
    {
        init_pose.latitude = msg->latitude;
        init_pose.longitude = msg->longitude;
        init_pose.altitude = msg->altitude;
        init = true;
        ROS_INFO("init_pose!");
        init_gps_pose = *msg;
    }
    else
    {
        gps_to_enu_Callback(msg);
    }
}

void odomcallback(const nav_msgs::OdometryConstPtr& msg)
{
    odom_path.header.stamp = ros::Time::now();
    odom_path.header.frame_id = "gps";
    geometry_msgs::PoseStamped odom_pose;
    odom_pose.header = odom_path.header;
    odom_pose.pose.position = msg->pose.pose.position;
    odom_path.poses.push_back(odom_pose);
    odom_path_pub_.publish(odom_path);
}

void publishTf1(const ros::TimerEvent&)
{
    if (!tf_published)
    {
        // 创建tf发布
        static tf::TransformBroadcaster br;
        tf::Transform transformpub;

        // 设置平移部分为零
        transformpub.setOrigin(tf::Vector3(0, 0, 0));

        // 设置旋转部分，假设只有Z轴方向的旋转
        tf::Quaternion q1;
        // q1.setRPY(0, 0, (angle - 90) * M_PI / 180);
        q1.setRPY(0, 0, -1.57079633);
        transformpub.setRotation(q1);

        // 发布tf变换
        br.sendTransform(
            tf::StampedTransform(transformpub, ros::Time::now(), source_frame, target_frame));
    }
}

void publishTf2(const ros::TimerEvent&)
{
    if (rt_calculated && tf_published)
    {
        double yaw_angle = atan2(rt(1, 0), rt(0, 0));
        static tf::TransformBroadcaster br;
        tf::Transform transformpub;
        // 设置平移部分为零
        transformpub.setOrigin(tf::Vector3(0, 0, 0));
        // 设置旋转部分，假设只有Z轴方向的旋转
        tf::Quaternion q1;
        q1.setRPY(0, 0, -yaw_angle);
        transformpub.setRotation(q1);
        // 发布tf变换
        br.sendTransform(
            tf::StampedTransform(transformpub, ros::Time::now(), source_frame, target_frame));
    }
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "gps_to_rviz");
    ros::NodeHandle n;
    ros::NodeHandle priv_n("~");
    //参数加载
    n.param<std::string>("heading_topic", heading_topic, "/mavros/global_position/compass_hdg");
    n.param<std::string>("gps_topic", gps_topic, "/mavros/global_position/global");
    n.param<std::string>("gps_init_pose_topic", gps_init_pose_topic, "/gps_init_pose");
    n.param<std::string>("odom_topic", odom_topic, "/gazebo_odom");
    n.param<std::string>("gps_init_path_topic", gps_init_path_topic, "/gps_init_path");
    n.param<std::string>("path_transformed_topic", path_transformed_topic, "/path_transformed");
    n.param<std::string>("gps_to_map_state_topic", gps_to_map_state_topic, "/gps_to_map_state");
    n.param<std::string>("gps_transformed_pose_topic", gps_transformed_pose_topic,
                         "/gps_transformed_pose");
    n.param<std::string>("odom_path_topic", odom_path_topic, "/odom_path");
    n.param<std::string>("source_frame", source_frame, "gps");
    n.param<std::string>("target_frame", target_frame, "map");

    n.param("init_distance", init_distance, 1);

    //话题订阅
    heading_sub = n.subscribe(heading_topic, 10, headingCallback);
    pose_sub = n.subscribe(gps_topic, 10, pose_sub_callback);
    odom_path_sub = n.subscribe(odom_topic, 10, odomcallback);
    // gps转平面后的点与里程计点时间同步，以便能够将一组点一一对应起来
    message_filters::Subscriber<geometry_msgs::PoseStamped> gps_sub(n, gps_init_pose_topic, 1);
    message_filters::Subscriber<nav_msgs::Odometry> odom_sub(n, odom_topic, 1);
    typedef message_filters::sync_policies::ApproximateTime<geometry_msgs::PoseStamped,
                                                            nav_msgs::Odometry>
        MySyncPolicy;
    message_filters::Synchronizer<MySyncPolicy> sync(MySyncPolicy(10), gps_sub, odom_sub);
    sync.registerCallback(boost::bind(&slove_rt_callback, _1, _2));

    //话题发布
    gps_init_path_pub_ = n.advertise<nav_msgs::Path>(gps_init_path_topic, 10);
    gps_init_pose_pub_ = n.advertise<geometry_msgs::PoseStamped>(gps_init_pose_topic, 10);
    path_transformed_pub_ = n.advertise<nav_msgs::Path>(path_transformed_topic, 10);
    state_pub_ = n.advertise<std_msgs::Int8>(gps_to_map_state_topic, 10);
    pose_transformed_pub_ = n.advertise<geometry_msgs::PoseStamped>(gps_transformed_pose_topic, 10);
    odom_path_pub_ = n.advertise<nav_msgs::Path>(odom_path_topic, 10);
    pose_pub_ = n.advertise<sensor_msgs::NavSatFix>("/init_gps_pose", 10);  //发布初始化的经纬度坐标

    //在未接收到gps消息前发布/gps_to_map_state值为0
    ros::Rate rate(10);
    while (ros::ok() && !init)
    {
        state_msg.data = 0;
        state_pub_.publish(state_msg);
        ros::spinOnce();
        rate.sleep();
    }

    ros::Timer tf_timer = n.createTimer(ros::Duration(0.01), publishTf1);
    ros::Timer timer = n.createTimer(ros::Duration(0.01), publishTf2);
    ros::spin();
    return 0;
}
