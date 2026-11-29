#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/OccupancyGrid.h>
#include <string>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/passthrough.h>
#include <vector>
#include <cmath>
#include <limits>
#include <mutex>

class PointCloudToOccupancyGridNode
{
public:
    PointCloudToOccupancyGridNode() : tf_listener_(tf_buffer_), current_height_(0.0)
    {
        ros::NodeHandle private_nh("~");

        // 加载参数
        private_nh.param<std::string>("target_frame", target_frame_, "map");
        private_nh.param<double>("transform_tolerance", transform_tolerance_, 0.01);
        private_nh.param<double>("min_height", min_height_, 0.1);
        private_nh.param<double>("max_height", max_height_, 1.0);
        private_nh.param<double>("map_resolution", map_resolution_, 0.05);
        private_nh.param<int>("map_width", map_width_, 200);
        private_nh.param<int>("map_height", map_height_, 200);
        private_nh.param<double>("origin_x", origin_x_, -5.0);
        private_nh.param<double>("origin_y", origin_y_, -5.0);
        private_nh.param<std::string>("cloud_topic", cloud_topic_, "/pointcloud");
        private_nh.param<std::string>("odom_topic", odom_topic_, "/odom");
        private_nh.param<std::string>("map_topic", map_topic_, "/map");

        // 订阅点云和里程计
        cloud_sub_ = private_nh.subscribe(cloud_topic_, 1,
                                          &PointCloudToOccupancyGridNode::cloudCallback, this);
        odom_sub_ = private_nh.subscribe(odom_topic_, 1,
                                         &PointCloudToOccupancyGridNode::odomCallback, this);

        // 发布栅格地图
        map_pub_ = private_nh.advertise<nav_msgs::OccupancyGrid>(map_topic_, 1, true);

        // 初始化地图
        initializeMap();
    }

    void initializeMap()
    {
        map_.info.resolution = map_resolution_;
        map_.info.width = map_width_;
        map_.info.height = map_height_;
        map_.info.origin.position.x = origin_x_;
        map_.info.origin.position.y = origin_y_;
        map_.info.origin.position.z = 0.0;
        map_.info.origin.orientation.w = 1.0;

        // 初始化为未知区域 (-1)
        map_.data.assign(map_width_ * map_height_, -1);
        map_.header.frame_id = target_frame_;
    }

    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg)
    {
        std::lock_guard<std::mutex> lock(height_mutex_);
        current_height_ = msg->pose.pose.position.z;
    }

    void cloudCallback(const sensor_msgs::PointCloud2::ConstPtr& cloud_msg)
    {
        double current_z;
        {
            std::lock_guard<std::mutex> lock(height_mutex_);
            current_z = current_height_;
        }

        // 动态高度范围
        double dynamic_min_z = -min_height_;
        double dynamic_max_z = max_height_;

        // TF变换
        if (!tf_buffer_.canTransform(target_frame_, cloud_msg->header.frame_id,
                                     cloud_msg->header.stamp, ros::Duration(transform_tolerance_)))
        {
            ROS_WARN_THROTTLE(1.0, "TF transform not available");
            return;
        }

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

        // 转换为PCL并处理
        pcl::PointCloud<pcl::PointXYZ> pcl_cloud;
        pcl::fromROSMsg(transformed_cloud, pcl_cloud);

        // 更新地图
        updateOccupancyGrid(pcl_cloud, dynamic_min_z, dynamic_max_z);

        // 发布地图
        map_.header.stamp = ros::Time::now();
        map_pub_.publish(map_);
    }

private:
    void
    updateOccupancyGrid(const pcl::PointCloud<pcl::PointXYZ>& cloud, double min_z, double max_z)
    {
        // 临时地图用于本次更新
        // std::vector<int8_t> temp_map(map_.data.size(), -1);
        map_.data.assign(map_width_ * map_height_, -1);

        for (const auto& point : cloud.points)
        {
            // 高度过滤
            if (point.z < min_z || point.z > max_z)
                continue;

            // 转换为地图坐标
            int grid_x = static_cast<int>((point.x - origin_x_) / map_resolution_);
            int grid_y = static_cast<int>((point.y - origin_y_) / map_resolution_);

            // 边界检查
            if (grid_x < 0 || grid_x >= map_width_ || grid_y < 0 || grid_y >= map_height_)
                continue;

            int index = grid_y * map_width_ + grid_x;

            // 标记为占据 (100)
            map_.data[index] = 100;
        }

        // // 地图融合（简单覆盖）
        // for (size_t i = 0; i < map_.data.size(); ++i)
        // {
        //     if (temp_map[i] != -1)
        //     {
        //         map_.data[i] = temp_map[i];
        //     }
        // }
    }

    ros::Subscriber cloud_sub_;
    ros::Subscriber odom_sub_;
    ros::Publisher map_pub_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    double current_height_;
    std::mutex height_mutex_;

    nav_msgs::OccupancyGrid map_;

    // 参数
    std::string target_frame_;
    double transform_tolerance_;
    double min_height_;
    double max_height_;
    double map_resolution_;
    int map_width_;
    int map_height_;
    double origin_x_;
    double origin_y_;
    std::string cloud_topic_;
    std::string odom_topic_;
    std::string map_topic_;
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "pointcloud_to_occupancy_grid_node");
    PointCloudToOccupancyGridNode node;
    ros::spin();
    return 0;
}