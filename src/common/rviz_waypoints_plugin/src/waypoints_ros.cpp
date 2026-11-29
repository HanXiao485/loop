/*
 * @Author       : rxl-wsl-ser 787053789@qq.com
 * @Date         : 2024-04-27 13:57:56
 * @LastEditors  : rxl-wsl-ser 787053789@qq.com
 * @LastEditTime : 2024-05-19 12:21:36
 * @FilePath     : /ifc_plus/src/common/rviz_waypoints_plugin/src/waypoints_ros.cpp
 * @Description  :
 *
 * Copyright (c) 2024 by rxl-wsl-ser, All Rights Reserved.
 */

#include "waypoints_ros.h"
#include "mavros_msgs/WaypointList.h"
#include "ros/init.h"
#include "ros/publisher.h"
#include "ros/time.h"
#include "std_msgs/Int8.h"
#include <vector>
namespace rviz_waypoints_plugin
{
WaypointsRos::WaypointsRos() : node_handle_(std::make_unique<ros::NodeHandle>())
{
    init();
}
WaypointsRos::~WaypointsRos() {}

void WaypointsRos::init()
{
    // ros::init()
    pub_waypoints_ = std::make_unique<ros::Publisher>(
        node_handle_->advertise<mavros_msgs::WaypointList>("/waypointslist", 1));
    pub_explore_ = std::make_unique<ros::Publisher>(
        node_handle_->advertise<std_msgs::Int8>("/explore_mode", 1));

    sub_waypoint_stop_ =
        node_handle_->subscribe("/waypoint_stop", 10, &WaypointsRos::waypoint_stop_cb, this);
    sub_goal_reach_ =
        node_handle_->subscribe("/explore_stop", 10, &WaypointsRos::goal_reach_cb, this);
}

bool WaypointsRos::waypoints_pub(mavros_msgs::WaypointList& waypoints_list)
{
    if (waypoints_list.waypoints.empty())
    {
        return false;
    }
    else
    {
        pub_waypoints_->publish(waypoints_list);

        return true;
    }
}

void WaypointsRos::pub_explore_car()
{
    std_msgs::Int8 car_explore;
    car_explore.data = 1;
    pub_explore_->publish(car_explore);
}

void WaypointsRos::pub_explore_fly()
{
    std_msgs::Int8 fly_explore;
    fly_explore.data = 2;
    pub_explore_->publish(fly_explore);
}

void WaypointsRos::waypoint_stop_cb(const std_msgs::Bool::ConstPtr& msg)
{
    static bool last_msg = false;
    if (last_msg != msg->data)
    {
        last_msg = msg->data;
        if (msg->data == true)
        {
            waypoint_stop_ = msg->data;
        }
    }
}

void WaypointsRos::goal_reach_cb(const std_msgs::Bool::ConstPtr& msg)
{
    explore_stop_ = true;
}

geometry_msgs::Pose WaypointsRos::getCurrentPose()
{
    auto trans = listenTf("map", "base_link", ros::Time(0));
    geometry_msgs::Pose pose;
    pose.position.x = trans.transform.translation.x;
    pose.position.y = trans.transform.translation.y;
    pose.position.z = trans.transform.translation.z;
    pose.orientation = trans.transform.rotation;

    return pose;
}

geometry_msgs::TransformStamped WaypointsRos::listenTf(const std::string& DstFrame,
                                                       const std::string& SrcFrame,
                                                       const ros::Time& Time)
{
    try
    {
        return buffer_.lookupTransform(DstFrame, SrcFrame, Time, ros::Duration(1.0));
    }
    catch (tf2::TransformException& e)
    {
        ROS_ERROR("%s", e.what());
        return geometry_msgs::TransformStamped();
    }
}
}  // namespace rviz_waypoints_plugin