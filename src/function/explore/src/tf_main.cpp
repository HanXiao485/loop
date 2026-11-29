#include <explore/explore.h>
#include <tf2_ros/transform_listener.h>
#include <pluginlib/class_loader.hpp>
#include <thread>
#include "geometry_msgs/TransformStamped.h"
#include "ros/duration.h"
#include "ros/publisher.h"
#include "tf/tf.h"
#include "tf/transform_listener.h"
#include "tf/message_filter.h"
#include "tf/transform_broadcaster.h"
#include "nodelet/nodelet.h"
#include "pluginlib/class_loader_base.hpp"
#include "ros/init.h"
#include "ros/node_handle.h"
#include "ros/rate.h"
#include "ros/subscriber.h"
#include "std_msgs/Bool.h"
#include "tf2_ros/transform_broadcaster.h"
#include "sensor_msgs/LaserScan.h"
using namespace std;
using namespace explore;
bool explore_flag{ false };
bool explore_state_flag{ true };
sensor_msgs::LaserScan scan_data;
ros::Publisher pub_scan;

void explore_command_cb(const std_msgs::Bool::ConstPtr& msg)
{
    cout << "explore_flag = " << explore_flag << endl;
    explore_flag = msg->data;
}

void explore_state_cb(const std_msgs::Bool::ConstPtr& msg)
{
    explore_state_flag = msg->data;
}

void scan_cb(const sensor_msgs::LaserScan::ConstPtr& scan)
{
    scan_data = *scan;
    scan_data.header.frame_id = "laser_gmapping";
    pub_scan.publish(scan_data);
}

void publishTransform() {}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "gmapping");
    ros::NodeHandle nh("~");
    cout << "start  " << endl;
    explore_flag = false;
    explore_state_flag = true;
    double rate;
    nh.param("rate", rate, 50.0);
    ros::Rate rate_loop = rate;
    ros::Subscriber sub_start_explore = nh.subscribe("/explore_command", 10, &explore_command_cb);
    ros::Subscriber sub_explore_state = nh.subscribe("/explore_state", 10, &explore_state_cb);
    ros::Subscriber sub_scan = nh.subscribe("/scan", 10, &scan_cb);
    pub_scan = nh.advertise<sensor_msgs::LaserScan>("/scan_data", 10);

    tf::TransformBroadcaster broadcaster;
    tf::TransformListener listener;
    tf::Transform gmapping_base_link_to_laser_;
    tf::Transform gmapping_odom_to_base_link_;
    tf::StampedTransform transform;

    tf2_ros::TransformBroadcaster tf_broadcaster;
    tf2_ros::Buffer tfBuffer;
    tf2_ros::TransformListener tfListener(tfBuffer);
    geometry_msgs::TransformStamped transform1;

    while (ros::ok())
    {
        // transform1 =
        //     tfBuffer.lookupTransform("base_link", "laser", ros::Time(0), ros::Duration(10.0));
        // transform1.header.frame_id = "base_link_gmapping";
        // transform1.child_frame_id = "laser_gmapping";
        // tf_broadcaster.sendTransform(transform1);

        // transform1 =
        //     tfBuffer.lookupTransform("odom", "base_link", ros::Time(0), ros::Duration(10.0));
        // transform1.header.frame_id = "odom_gmapping";
        // transform1.child_frame_id = "base_link_gmapping";
        // tf_broadcaster.sendTransform(transform1);
        try
        {
            ros::Time tf_expiration = ros::Time::now() + ros::Duration(0.1);

            listener.lookupTransform("base_link", "laser", ros::Time(0), transform);
            gmapping_base_link_to_laser_.setOrigin(transform.getOrigin());
            gmapping_base_link_to_laser_.setRotation(transform.getRotation());
            broadcaster.sendTransform(tf::StampedTransform(gmapping_base_link_to_laser_,
                                                           tf_expiration, "base_link_gmapping",
                                                           "laser_gmapping"));

            listener.lookupTransform("odom", "base_link", ros::Time(0), transform);
            gmapping_odom_to_base_link_.setOrigin(transform.getOrigin());
            gmapping_odom_to_base_link_.setRotation(transform.getRotation());
            broadcaster.sendTransform(tf::StampedTransform(
                gmapping_odom_to_base_link_, tf_expiration, "odom_gmapping", "base_link_gmapping"));
        }
        catch (tf2::TransformException& ex)
        {
            ROS_ERROR("TF Error: %s", ex.what());
        }
        ros::spinOnce();
        rate_loop.sleep();
    }

    return 0;
}
