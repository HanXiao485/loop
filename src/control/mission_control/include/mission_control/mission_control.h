/*
 * @Author       : nuc 787053789@qq.com
 * @Date         : 2024-03-08 16:54:01
 * @LastEditors  : rxl-nuc 787053789@qq.com
 * @LastEditTime : 2025-09-04 18:31:31
 * @FilePath     : mission_control.h
 * @Description  :
 *
 * Copyright (c) 2024 by nuc, All Rights Reserved.
 */

#pragma once
#include "geometry_msgs/PoseStamped.h"
#include "mavros_msgs/Waypoint.h"
#include "geometry_msgs/Quaternion.h"
#include "ros/init.h"
#include "ros/node_handle.h"
#include "ros/publisher.h"
#include "ros/rate.h"
#include "ros/ros.h"
#include "ros/subscribe_options.h"
#include "ros/subscriber.h"
#include "mavros_msgs/WaypointList.h"
#include "ros/time.h"
#include "std_msgs/Bool.h"
#include "mavros_msgs/Waypoint.h"
#include "mavros_msgs/CommandBool.h"
#include "mavros_msgs/State.h"
#include "mavros_msgs/ExtendedState.h"
#include "mavros_msgs/OverrideRCIn.h"
#include "mavros_msgs/RCIn.h"
#include "std_msgs/Int8.h"
#include <cstdint>
#include <tf/transform_listener.h>
#include <tf/transform_broadcaster.h>
#include "mission_control/gps_to_enu.hpp"
#include <sensor_msgs/NavSatFix.h>
// #include <Eigen/Core>
// #include <Eigen/Geometry>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_listener.h>

using namespace std;
#define GPS 30
#define MAP 31

enum MissionMode
{
    WAIT,
    MISSION,
    AWAIT,
    PHOTO,
};

enum PhotoMode
{
    START,
    STOP,
};

class MissionControl
{
public:
    MissionControl();
    ~MissionControl();

    ros::NodeHandle nh_;
    ros::Rate rate_loop_;
    ros::Subscriber sub_local_waypoints_;
    ros::Subscriber sub_goal_reach_;
    ros::Subscriber sub_photo_state_;           //订阅拍照状态
    ros::Subscriber sub_mavros_state;           //连接状态
    ros::Subscriber sub_mavros_extended_state;  //飞机车模态
    ros::Subscriber sub_joy_;                   //订阅手柄遥控器
    ros::Subscriber sub_rc_in;                  //订阅subs遥控器
    ros::Subscriber sub_explore_start_;         //订阅探索开始话题
    ros::Subscriber sub_explore_stop_;          //订阅探索结束话题
    ros::Subscriber sub_gps_to_map_state_;      //订阅gps和map坐标变换状态
    ros::Subscriber sub_init_gps_pose_;         //订阅初始化的gps坐标
    ros::Subscriber sub_waypoint_yaw_state_;    //订阅航点yaw状态

    ros::Publisher pub_flycar_goal_;        //发布陆空目标点
    ros::Publisher pub_photo_mode_;         //发布拍照话题
    ros::Publisher pub_waypoint_stop_;      //发布航线完成话题
    ros::Publisher pub_waypoint_yaw_mode_;  //发布航点yaw模式

    ros::ServiceClient srv_arming;  //解锁上锁

    tf::TransformListener tf_listener;

    tf::StampedTransform transform;

    geometry_msgs::PoseStamped goal_now_;
    mavros_msgs::Waypoint waypoint_;
    vector<mavros_msgs::Waypoint> waypointlist_;
    mavros_msgs::State mavros_state_;
    mavros_msgs::ExtendedState mavros_extended_state_;
    mavros_msgs::OverrideRCIn joy_data_;
    int channel_5_;
    std_msgs::Int8 gps_to_map_state_;
    int8_t gps_to_map_state_now_;
    gps_to_enu::GpsPose init_pose;

    uint32_t seq_;  //航点编号
    MissionMode state_;
    PhotoMode photomode_;
    bool goal_reach_{ false };
    bool flag_begin_time_{ false };
    uint8_t flag_photo_success_{ 0 };
    bool explore_flag_{ false };  //探索标志位，0表示没有探索，1表示正在探索
    uint8_t waypoint_yaw_mode_{ 0 };  //航点yaw模式，0表示未完成航向偏转，1表示完成航向偏转
    ros::Time begin_;
    uint16_t await_time_;
    int i_, j_ = 0;

    void run();

    void sub_local_waypoints_cb(const mavros_msgs::WaypointList::ConstPtr& msg);
    void sub_goal_reach_cb(const std_msgs::Bool::ConstPtr& msg)
    {
        goal_reach_ = msg->data;
    }
    void sub_photo_state_cb(const std_msgs::Int8::ConstPtr& msg)
    {
        flag_photo_success_ = msg->data;
    }
    void sub_explore_start_cb(const std_msgs::Int8::ConstPtr& msg)
    {
        if (msg->data == 1 || msg->data == 2)
        {
            explore_flag_ = true;
        }
    }
    void sub_explore_stop_cb(const std_msgs::Bool::ConstPtr& msg)
    {
        if (msg->data)
        {
            explore_flag_ = false;
        }
    }

    void waypoint_yaw_state_cb(const std_msgs::Int8::ConstPtr& msg)
    {
        waypoint_yaw_mode_ = msg->data;
    }

    bool get_goal(mavros_msgs::Waypoint& waypoint, geometry_msgs::PoseStamped& goal);
    geometry_msgs::Quaternion get_quaternion(double yaw);

    bool arm(bool arm);
    void mavros_state(const mavros_msgs::State::ConstPtr& msg);
    void mavros_extended_state(const mavros_msgs::ExtendedState::ConstPtr& msg);
    void joy_cb(const mavros_msgs::OverrideRCIn::ConstPtr& msg);
    void rc_in_cb(const mavros_msgs::RCIn::ConstPtr& msg);
    void gps_to_map_state_cb(const std_msgs::Int8& msg)
    {
        gps_to_map_state_.data = msg.data;
    }
    void init_gps_pose_cb(const sensor_msgs::NavSatFixConstPtr& msg);

    bool gps_goal_reach();
    geometry_msgs::PoseStamped gps_to_map(geometry_msgs::PoseStamped gps_pose);
    geometry_msgs::PoseStamped waypoint_to_map(mavros_msgs::Waypoint waypoint);
    std::string get_modal_type(int type)
    {
        std::string modal_type;
        switch (type)
        {
            case 0: modal_type = "car"; break;
            case 1: modal_type = "fly"; break;
            default: modal_type = "unknown";
        }
        return modal_type;
    }

private:
};