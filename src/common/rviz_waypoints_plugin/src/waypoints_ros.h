/*
 * @Author       : rxl-wsl-ser 787053789@qq.com
 * @Date         : 2024-04-27 13:57:51
 * @LastEditors  : rxl-wsl-ser 787053789@qq.com
 * @LastEditTime : 2024-05-19 12:29:35
 * @FilePath     : /ifc_plus/src/common/rviz_waypoints_plugin/src/waypoints_ros.h
 * @Description  :
 *
 * Copyright (c) 2024 by rxl-wsl-ser, All Rights Reserved.
 */

#pragma once
#include "ros/publisher.h"
#include "ros/ros.h"
#include "mavros_msgs/Waypoint.h"
#include "mavros_msgs/WaypointList.h"
#include <Eigen/Dense>
#include <tf2_ros/buffer.h>
#include <cstdint>
#include "geometry_msgs/Pose.h"
#include "geometry_msgs/TransformStamped.h"
#include "std_msgs/Bool.h"
#include "std_msgs/Int8.h"

namespace rviz_waypoints_plugin
{
class WaypointsRos
{
public:
    WaypointsRos();
    ~WaypointsRos();

    // private:
    void init();
    bool waypoints_pub(mavros_msgs::WaypointList& waypoints_4d);
    void pub_explore_car();
    void pub_explore_fly();
    void waypoint_stop_cb(const std_msgs::Bool::ConstPtr& msg);
    void goal_reach_cb(const std_msgs::Bool::ConstPtr& msg);
    geometry_msgs::Pose getCurrentPose();
    geometry_msgs::TransformStamped
    listenTf(const std::string& DstFrame, const std::string& SrcFrame, const ros::Time& Time);
    // private:
    std::unique_ptr<ros::NodeHandle> node_handle_{ nullptr };
    std::unique_ptr<ros::Publisher> pub_waypoints_{ nullptr };
    std::unique_ptr<ros::Publisher> pub_explore_{ nullptr };
    ros::Subscriber sub_waypoint_stop_, sub_goal_reach_;
    tf2_ros::Buffer buffer_;
    bool waypoint_stop_{ false };
    bool explore_stop_{ false };
};
}  // namespace rviz_waypoints_plugin