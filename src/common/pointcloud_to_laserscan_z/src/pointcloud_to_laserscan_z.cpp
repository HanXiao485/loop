#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/LaserScan.h>
#include <nav_msgs/Odometry.h>
#include <string>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <vector>
#include <cmath>
#include <limits>
#include <mutex>

class PointCloudToLaserScanNode
{
public:
    PointCloudToLaserScanNode() : tf_listener_(tf_buffer_), current_height_(0.0)
    {
        ros::NodeHandle private_nh("~");

        // 加载参数
        private_nh.param<std::string>("target_frame", target_frame_, "base_link");
        ROS_INFO("target_frame: %s", target_frame_.c_str());
        private_nh.param<double>("transform_tolerance", transform_tolerance_, 0.01);
        private_nh.param<double>("min_height", min_height_, 0.1);
        private_nh.param<double>("max_height", max_height_, 0.2);
        private_nh.param<double>("angle_min", angle_min_, -M_PI);
        private_nh.param<double>("angle_max", angle_max_, M_PI);
        private_nh.param<double>("angle_increment", angle_increment_, 0.0087);
        private_nh.param<double>("scan_time", scan_time_, 0.1);
        private_nh.param<double>("range_min", range_min_, 0.1);
        private_nh.param<double>("range_max", range_max_, 40.0);
        private_nh.param<bool>("use_inf", use_inf_, true);
        private_nh.param<double>("inf_epsilon", inf_epsilon_, 1.0);
        private_nh.param<std::string>("cloud_topic", cloud_topic_, "/pointcloud");
        private_nh.param<std::string>("odom_topic", odom_topic_, "/odom");
        private_nh.param<std::string>("scan_topic", scan_topic_, "/scan");

        // 计算激光扫描参数
        num_bins_ = static_cast<int>((angle_max_ - angle_min_) / angle_increment_);

        // 订阅点云和里程计
        cloud_sub_ =
            private_nh.subscribe(cloud_topic_, 1, &PointCloudToLaserScanNode::cloudCallback, this);
        odom_sub_ =
            private_nh.subscribe(odom_topic_, 1, &PointCloudToLaserScanNode::odomCallback, this);

        // 发布激光扫描
        scan_pub_ = private_nh.advertise<sensor_msgs::LaserScan>(scan_topic_, 1);
    }

    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg)
    {
        // 更新当前高度（Z轴位置）
        std::lock_guard<std::mutex> lock(height_mutex_);
        current_height_ = msg->pose.pose.position.z;
    }

    void cloudCallback(const sensor_msgs::PointCloud2::ConstPtr& cloud_msg)
    {
        // 获取当前高度
        double current_z;
        {
            std::lock_guard<std::mutex> lock(height_mutex_);
            current_z = current_height_;
        }

        // 计算动态高度范围
        double dynamic_min_z = -min_height_;
        double dynamic_max_z = max_height_;

        // 等待必要的TF变换
        if (!tf_buffer_.canTransform(target_frame_, cloud_msg->header.frame_id,
                                     cloud_msg->header.stamp, ros::Duration(transform_tolerance_)))
        {
            ROS_WARN_THROTTLE(1.0, "TF transform not available");
            return;
        }

        // 转换点云到目标坐标系
        sensor_msgs::PointCloud2 transformed_cloud;
        try
        {
            geometry_msgs::TransformStamped transform = tf_buffer_.lookupTransform(
                target_frame_, cloud_msg->header.frame_id, cloud_msg->header.stamp);
            tf2::doTransform(*cloud_msg, transformed_cloud, transform);
        }
        catch (tf2::TransformException& ex)
        {
            ROS_WARN("TF exception: %s", ex.what());
            return;
        }

        // 转换为PCL点云
        pcl::PointCloud<pcl::PointXYZ> pcl_cloud;
        pcl::fromROSMsg(transformed_cloud, pcl_cloud);

        // 初始化激光扫描数据
        sensor_msgs::LaserScan scan_msg;
        scan_msg.header.stamp = cloud_msg->header.stamp;
        scan_msg.header.frame_id = target_frame_;
        scan_msg.angle_min = angle_min_;
        scan_msg.angle_max = angle_max_;
        scan_msg.angle_increment = angle_increment_;
        scan_msg.time_increment = 0.0;
        scan_msg.scan_time = scan_time_;
        scan_msg.range_min = range_min_;
        scan_msg.range_max = range_max_;
        scan_msg.ranges.assign(num_bins_, use_inf_ ? std::numeric_limits<float>::infinity() :
                                                     range_max_ + inf_epsilon_);

        // 处理每个点
        for (const auto& point : pcl_cloud.points)
        {
            // 动态高度过滤（基于当前Z轴位置）
            if (point.z < dynamic_min_z || point.z > dynamic_max_z)
                continue;

            // 计算极坐标
            float range = std::hypot(point.x, point.y);
            float angle = std::atan2(point.y, point.x);

            // 范围过滤
            if (range < range_min_ || range > range_max_)
                continue;

            // 角度过滤
            if (angle < angle_min_ || angle > angle_max_)
                continue;

            // 计算bin索引
            int bin_index = static_cast<int>((angle - angle_min_) / angle_increment_);
            if (bin_index < 0 || bin_index >= num_bins_)
                continue;

            // 更新最近距离
            if (range < scan_msg.ranges[bin_index])
            {
                scan_msg.ranges[bin_index] = range;
            }
        }

        // 处理无穷大值
        if (!use_inf_)
        {
            for (auto& range : scan_msg.ranges)
            {
                if (std::isinf(range))
                {
                    range = range_max_ + inf_epsilon_;
                }
            }
        }

        // 发布激光扫描
        scan_pub_.publish(scan_msg);
    }

private:
    ros::Subscriber cloud_sub_;
    ros::Subscriber odom_sub_;
    ros::Publisher scan_pub_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    // 线程安全的高度存储
    double current_height_;
    std::mutex height_mutex_;

    // 参数
    std::string target_frame_;
    double transform_tolerance_;
    double min_height_;  // 向下延伸高度
    double max_height_;  // 向上延伸高度
    double angle_min_;
    double angle_max_;
    double angle_increment_;
    double scan_time_;
    double range_min_;
    double range_max_;
    bool use_inf_;
    double inf_epsilon_;
    int num_bins_;
    std::string cloud_topic_;
    std::string odom_topic_;
    std::string scan_topic_;
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "pointcloud_to_laserscan_z_node");
    PointCloudToLaserScanNode node;
    ros::spin();
    return 0;
}