/*
 * @Author       : nuc 787053789@qq.com
 * @Date         : 2024-03-08 16:54:01
 * @LastEditors  : rxl-nuc 787053789@qq.com
 * @LastEditTime : 2025-09-04 18:37:11
 * @FilePath     : mission_control.cpp
 * @Description  :
 *
 * Copyright (c) 2024 by nuc, All Rights Reserved.
 */

#include "mission_control/mission_control.h"
#include "geometry_msgs/PoseStamped.h"
#include "geometry_msgs/Quaternion.h"
#include "ros/time.h"
#include "tf/transform_datatypes.h"
#include <cmath>
using namespace std;

MissionControl::MissionControl() : rate_loop_(30)
{
    state_ = WAIT;
    photomode_ = START;

    await_time_ = 3;
    rate_loop_ = 30;
    seq_ = 0;
    channel_5_ = 1000;
    i_ = 0;
    j_ = 0;

    goal_reach_ = false;
    flag_begin_time_ = false;
    flag_photo_success_ = 0;
    waypointlist_.clear();

    sub_goal_reach_ = nh_.subscribe("/goal_reach", 10, &MissionControl::sub_goal_reach_cb, this);
    sub_local_waypoints_ =
        nh_.subscribe("/local_waypoints", 10, &MissionControl::sub_local_waypoints_cb, this);
    sub_photo_state_ = nh_.subscribe("/photo_state", 10, &MissionControl::sub_photo_state_cb, this);
    sub_mavros_state = nh_.subscribe("/mavros/state", 10, &MissionControl::mavros_state, this);
    sub_mavros_extended_state =
        nh_.subscribe("/mavros/extended_state", 10, &MissionControl::mavros_extended_state, this);
    sub_joy_ = nh_.subscribe("/flycar_joy", 10, &MissionControl::joy_cb, this);
    sub_rc_in = nh_.subscribe("/mavros/rc/in", 10, &MissionControl::rc_in_cb, this);
    sub_explore_start_ =
        nh_.subscribe("/explore_mode", 10, &MissionControl::sub_explore_start_cb, this);
    sub_explore_stop_ =
        nh_.subscribe("/explore_stop", 10, &MissionControl::sub_explore_stop_cb, this);
    sub_gps_to_map_state_ =
        nh_.subscribe("/gps_to_map_state", 10, &MissionControl::gps_to_map_state_cb, this);
    sub_init_gps_pose_ =
        nh_.subscribe("/init_gps_pose", 10, &MissionControl::init_gps_pose_cb, this);
    sub_waypoint_yaw_state_ =
        nh_.subscribe("/waypoint_yaw_state", 10, &MissionControl::waypoint_yaw_state_cb, this);

    pub_flycar_goal_ = nh_.advertise<geometry_msgs::PoseStamped>("/flycar_goal", 10);
    pub_photo_mode_ = nh_.advertise<std_msgs::Int8>("/photo_mode", 10);
    pub_waypoint_stop_ = nh_.advertise<std_msgs::Bool>("/waypoint_stop", 10);
    pub_waypoint_yaw_mode_ = nh_.advertise<std_msgs::Int8>("/waypoint_yaw_mode", 10);

    srv_arming = nh_.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");

    ROS_INFO("mission_control init");

    run();
}

MissionControl::~MissionControl() {}

void MissionControl::run()
{
    while (ros::ok())
    {
        ros::spinOnce();

        switch (state_)
        {
            case WAIT:
            {
                if (channel_5_ > 1500)
                {
                    if (waypointlist_.empty())
                    {
                        i_ = 0;
                        if (j_ < 3)
                        {
                            ROS_INFO_STREAM("Waiting for goal ");
                            // ROS_INFO_STREAM_THROTTLE(5, "Waiting for goal ");
                            j_++;
                        }
                        std_msgs::Bool waypoint_stop;
                        waypoint_stop.data = true;
                        pub_waypoint_stop_.publish(waypoint_stop);
                        // mavros_extended_state_.landed_state==4
                        if (!explore_flag_)
                        {
                            // ROS_INFO_STREAM_THROTTLE(3, "explore_flag_ = " << explore_flag_);
                            if (mavros_extended_state_.vtol_state == 4 && mavros_state_.armed)
                            {
                                arm(false);
                            }
                        }
                    }
                    else
                    {
                        if (!gps_to_map_state_.data && waypointlist_.back().frame == GPS)
                        {
                            ROS_INFO("no gps");
                            waypointlist_.pop_back();
                            break;
                        }
                        std_msgs::Bool waypoint_stop;
                        waypoint_stop.data = false;
                        pub_waypoint_stop_.publish(waypoint_stop);
                        waypoint_ = waypointlist_.back();
                        if (get_goal(waypoint_, goal_now_))
                        {
                            gps_to_map_state_now_ = gps_to_map_state_.data;
                            waypointlist_.pop_back();
                            ROS_INFO_STREAM("exist " << waypointlist_.size() << " waypoints! ");
                            pub_flycar_goal_.publish(goal_now_);
                            state_ = MISSION;
                            ROS_INFO_STREAM("WAIT goal state ==> MISSION state ");
                        }
                        else
                        {
                            ROS_INFO_STREAM("get goal failure ");
                        }
                    }
                }
                else
                {
                    j_ = 0;
                    if (i_ < 3)
                    {
                        ROS_INFO_STREAM("manual mode ");
                        // ROS_INFO_STREAM_THROTTLE(5, "manual mode ");
                        i_++;
                    }
                    waypointlist_.clear();
                }
                break;
            }
            case MISSION:
            {
                // ROS_INFO_STREAM_THROTTLE(1, "MISSION state ");
                if (goal_reach_)
                {
                    if (gps_to_map_state_now_ == 2 || gps_goal_reach())
                    {
                        if (waypoint_.param1 == 0)
                        {
                            if (flag_begin_time_)
                            {
                                ros::Time now = ros::Time::now();
                                if (now.toSec() - begin_.toSec() > 2)
                                {
                                    flag_begin_time_ = false;
                                    goal_reach_ = false;
                                    state_ = WAIT;
                                    ROS_INFO_STREAM("MISSION state ==> WAIT goal state ");
                                }
                            }
                            else
                            {
                                begin_ = ros::Time::now();
                                flag_begin_time_ = true;
                            }
                        }
                        else if (waypoint_.param1 == 1)
                        {
                            // ROS_INFO_STREAM("AWAIT !!! ");
                            state_ = AWAIT;
                            ROS_INFO_STREAM("MISSION state ==> AWAIT state ");
                        }
                        else if (waypoint_.param1 == 2)
                        {
                            // ROS_INFO_STREAM("PHOTO !!! ");
                            state_ = PHOTO;
                            ROS_INFO_STREAM("MISSION state ==> PHOTO state ");
                        }
                        else
                        {
                            goal_reach_ = false;
                            state_ = WAIT;
                            ROS_INFO_STREAM("MISSION state ==> WAIT goal state ");
                            ROS_INFO_STREAM("param1 command error!!! ");
                        }
                    }
                    else
                    {
                        if (flag_begin_time_)
                        {
                            ros::Time now = ros::Time::now();
                            if (now.toSec() - begin_.toSec() > 2)
                            {
                                flag_begin_time_ = false;
                                goal_reach_ = false;
                                ROS_INFO("pub current target point again");
                                // 重新发布新的目标点
                                goal_now_ = waypoint_to_map(waypoint_);
                                pub_flycar_goal_.publish(goal_now_);
                                goal_reach_ = false;
                            }
                        }
                        else
                        {
                            begin_ = ros::Time::now();
                            flag_begin_time_ = true;
                        }
                    }
                }
                break;
            }
            case AWAIT:
            {
                // ROS_INFO_STREAM_THROTTLE(1, "AWAIT state ");

                if (flag_begin_time_)
                {
                    ros::Time now = ros::Time::now();
                    if (now.toSec() - begin_.toSec() > await_time_)
                    {
                        flag_begin_time_ = false;
                        waypoint_.param1 = 0;
                        state_ = MISSION;
                        ROS_INFO_STREAM("AWAIT state ==> MISSION state ");
                    }
                }
                else
                {
                    begin_ = ros::Time::now();
                    flag_begin_time_ = true;
                }
                break;
            }
            case PHOTO:
            {
                // ROS_INFO_STREAM_THROTTLE(1, "PHOTO state ");
                switch (photomode_)
                {
                    case START:
                    {
                        if (flag_begin_time_)
                        {
                            ros::Time now = ros::Time::now();
                            if (now.toSec() - begin_.toSec() > 10 || waypoint_yaw_mode_ == 1)
                            {
                                waypoint_yaw_mode_ = 0;
                                // flag_begin_time_ = false;
                                // 重新计时
                                begin_ = ros::Time::now();
                                // flag_begin_time_ = true;
                                photomode_ = STOP;
                                // 发布拍照话题命令
                                std_msgs::Int8 photo_mode;
                                photo_mode.data = 1;  // 开始拍照
                                pub_photo_mode_.publish(photo_mode);
                                ROS_INFO("pub photo mode = 1");
                            }
                        }
                        else
                        {
                            begin_ = ros::Time::now();
                            flag_begin_time_ = true;
                            std_msgs::Int8 waypoint_yaw_mode;
                            waypoint_yaw_mode.data = 1;
                            pub_waypoint_yaw_mode_.publish(waypoint_yaw_mode);
                            ROS_INFO("pub waypoint_yaw_mode mode = 1");
                        }
                        break;
                    }
                    case STOP:
                    {
                        if (flag_begin_time_)
                        {
                            ros::Time now = ros::Time::now();
                            if (now.toSec() - begin_.toSec() > 3)
                            {
                                flag_begin_time_ = false;
                                // 时间超时，默认拍照完成，继续执行航线。
                                flag_photo_success_ = 1;
                            }
                        }
                        else
                        {
                            begin_ = ros::Time::now();
                            flag_begin_time_ = true;
                        }
                        if (flag_photo_success_ == 1)
                        {
                            flag_photo_success_ = 0;
                            waypoint_.param1 = 0;
                            state_ = MISSION;
                            photomode_ = START;
                            ROS_INFO_STREAM("PHOTO state ==> MISSION state ");
                        }
                        break;
                    }
                }
                break;
            }
            default:
            {
                ROS_ERROR(" mode_now ERROR");
                return;
                break;
            }
        }
        rate_loop_.sleep();
    }
}

void MissionControl::sub_local_waypoints_cb(const mavros_msgs::WaypointList::ConstPtr& msg)
{
    waypointlist_.clear();
    ROS_INFO_STREAM("get " << msg->waypoints.size() << " waypoints! ");
    for (int i = msg->waypoints.size() - 1; i >= 0; i--)
    {
        waypointlist_.push_back(msg->waypoints[i]);
    }
}

bool MissionControl::get_goal(mavros_msgs::Waypoint& waypoint, geometry_msgs::PoseStamped& goal)
{
    if (waypoint.frame == GPS)
    {
        goal = waypoint_to_map(waypoint);
    }
    else if (waypoint.frame == MAP)
    {
        goal.header.stamp = ros::Time::now();
        goal.header.frame_id = get_modal_type(int(waypoint.param2));
        goal.pose.position.x = waypoint.x_lat;
        goal.pose.position.y = waypoint.y_long;
        goal.pose.position.z = waypoint.z_alt;
        goal.pose.orientation = get_quaternion(double(waypoint.param4));
    }
    else
    {
        ROS_WARN("waypoint.frame is error");
        return false;
    }
    if (goal.header.frame_id == "error" || goal.header.frame_id == "unknown")
    {
        ROS_WARN("waypoint.param2 modal is error");
        return false;
    }
    else
    {
        return true;
    }
}

geometry_msgs::Quaternion MissionControl::get_quaternion(double yaw)
{
    geometry_msgs::Quaternion q;
    // yaw = -yaw;
    q = tf::createQuaternionMsgFromYaw(yaw);
    // q.x = 0;
    // q.y = 0;
    // q.z = 0;
    // q.w = 0;
    return q;
}

// geometry_msgs::Quaternion MissionControl::get_quaternion(double yaw)
// {
//     geometry_msgs::Quaternion q;
//     q = tf::createQuaternionMsgFromYaw(yaw);

//     tf::Quaternion q_tf;
//     tf::quaternionMsgToTF(q,q_tf);

//     tf::Quaternion y_rotation;
//     y_rotation.setRPY(0,M_PI,0);

//     q_tf = y_rotation * q_tf;
//     geometry_msgs::Quaternion q_result;
//     tf::quaternionTFToMsg(q_tf,q_result);
//     return q_result;

// }

// 解锁上锁函数，arm=false为上锁，arm=true为解锁
bool MissionControl::arm(bool arm)
{
    mavros_msgs::CommandBool arming;
    arming.request.value = arm;
    srv_arming.call(arming);
    // arming.response.success;
    return 0;
}

/**
 * @description: mavros state回调函数
 * @param       [ConstPtr] &msg
 * @return      []
 */
void MissionControl::mavros_state(const mavros_msgs::State::ConstPtr& msg)
{
    // armed==0上锁状态
    // armed==1解锁状态
    // mode飞机模式
    mavros_state_ = *msg;
}

/**
 * @description: mavros extended state回调函数
 * @param       []
 * @return      []
 */
void MissionControl::mavros_extended_state(const mavros_msgs::ExtendedState::ConstPtr& msg)
{
    // vtol_state==3飞机模态
    // vtol_state==4车模态
    // landed_state==1已降落
    // landed_state==2车模式，在地上
    mavros_extended_state_ = *msg;
}

void MissionControl::joy_cb(const mavros_msgs::OverrideRCIn::ConstPtr& msg)
{
    // joy_data_ = *msg;
    channel_5_ = msg->channels[6];
}

void MissionControl::rc_in_cb(const mavros_msgs::RCIn::ConstPtr& msg)
{
    channel_5_ = msg->channels[6];
}

void MissionControl::init_gps_pose_cb(const sensor_msgs::NavSatFixConstPtr& msg)
{
    init_pose.altitude = msg->altitude;
    init_pose.latitude = msg->latitude;
    init_pose.longitude = msg->longitude;
}

bool MissionControl::gps_goal_reach()
{
    if (waypoint_.frame == MAP)
    {
        return true;
    }
    else
    {
        geometry_msgs::PoseStamped goal_map = waypoint_to_map(waypoint_);
        double x_error = goal_map.pose.position.x - goal_now_.pose.position.x;
        double y_error = goal_map.pose.position.y - goal_now_.pose.position.y;
        ROS_INFO("x_error = %f, y_error = %f", x_error, y_error);
        if (abs(x_error) < 3 && abs(y_error) < 3)
        {
            return true;
        }
        else
        {
            return false;
        }
    }
}

geometry_msgs::PoseStamped MissionControl::gps_to_map(geometry_msgs::PoseStamped gps_pose)
{
    // Eigen::Vector3d point_gps(gps_pose.pose.position.x, gps_pose.pose.position.y, 0);

    // Eigen::Vector3d point_map;

    geometry_msgs::PoseStamped map_pose;
    try
    {
        tf_listener.waitForTransform("gps", "map", ros::Time(0), ros::Duration(1.0));
        tf_listener.transformPose("map", gps_pose, map_pose);
        printf("gps_to_map: %f, %f, %f\n", map_pose.pose.position.x, map_pose.pose.position.y,
               map_pose.pose.position.z);
        return map_pose;
    }
    // try
    // {
    //     geometry_msgs::TransformStamped transformStamped;
    //     tf2_ros::Buffer tfBuffer;
    //     tf2_ros::TransformListener tfListener(tfBuffer);

    //     transformStamped = tfBuffer.lookupTransform("gps", "map", ros::Time(0));

    //     // Extract the rotation quaternion
    //     tf2::Quaternion q(
    //         transformStamped.transform.rotation.x, transformStamped.transform.rotation.y,
    //         transformStamped.transform.rotation.z, transformStamped.transform.rotation.w);

    //     // Convert quaternion to rotation matrix
    //     tf2::Matrix3x3 m(q);

    //     Eigen::Matrix3d eigen_matrix;
    //     eigen_matrix << m[0][0], m[0][1], m[0][2], m[1][0], m[1][1], m[1][2], m[2][0], m[2][1],
    //         m[2][2];

    //     point_map = eigen_matrix * point_gps;
    //     map_pose.header = gps_pose.header;
    //     map_pose.pose.position.x = point_map(0);
    //     map_pose.pose.position.y = point_map(1);
    //     map_pose.pose.position.z = 0;

    //     return map_pose;
    // }
    catch (tf::TransformException ex)
    {
        map_pose.header.frame_id = "error";
        ROS_WARN("111");
        ROS_WARN("%s", ex.what());
        // ros::Duration(1.0).sleep();
    }
    return map_pose;
}

geometry_msgs::PoseStamped MissionControl::waypoint_to_map(mavros_msgs::Waypoint waypoint)
{
    gps_to_enu::GpsPose gps_pose_waypoint;
    gps_pose_waypoint.latitude = waypoint.x_lat;
    gps_pose_waypoint.longitude = waypoint.y_long;
    gps_pose_waypoint.altitude = waypoint.z_alt;
    gps_to_enu::gps_to_enu_Transform(init_pose, gps_pose_waypoint);
    geometry_msgs::PoseStamped gps_pose, map_pose;
    double time = ros::Time::now().toSec() - 0.5;
    gps_pose.header.stamp = ros::Time().fromSec(time);
    gps_pose.header.frame_id = get_modal_type(int(waypoint.param2));
    gps_pose.pose.position.x = gps_pose_waypoint.latitude;
    gps_pose.pose.position.y = gps_pose_waypoint.longitude;
    gps_pose.pose.position.z = gps_pose_waypoint.altitude;
    gps_pose.pose.orientation = get_quaternion(-waypoint.param4 + M_PI / 2);

    map_pose = gps_to_map(gps_pose);
    return map_pose;
}
