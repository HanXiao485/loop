/*
 * @Author       : rxlilove 787053789@qq.com
 * @Date         : 2022-06-29 21:14:33
 * @LastEditors: rxl@rxl-hp 787053789@qq.com
 * @LastEditTime: 2022-09-07 09:49:02
 * @FilePath: /demo/src/demo1/src/hello.cpp
 * @Description  :
 *
 * Copyright (c) 2022 by rxlilove 787053789@qq.com, All Rights Reserved.
 */
#include "ros/init.h"
#include "ros/node_handle.h"
#include "ros/publisher.h"
#include "ros/rate.h"
#include "ros/ros.h"
#include "geometry_msgs/PoseStamped.h"
#include "geometry_msgs/PoseArray.h"
#include "geometry_msgs/Pose.h"
#include "mavros_msgs/RCIn.h"

using namespace std;
/**
 * @description:
 * @param       {int} argc
 * @param       {char**} argv
 * @return      {*}
 */
int main(int argc, char** argv)
{
    ros::init(argc, argv, "joy_pub");
    ros::NodeHandle nh;
    ros::Publisher pub_fly_rc_in = nh.advertise<mavros_msgs::RCIn>("/fly_rc_in", 10);
    float output_rate;
    nh.param<float>("/output_rate", output_rate, 30);

    mavros_msgs::RCIn fly_rc_in;
    fly_rc_in.channels.push_back(1500);
    fly_rc_in.channels.push_back(1500);
    fly_rc_in.channels.push_back(1500);
    fly_rc_in.channels.push_back(1500);
    fly_rc_in.channels.push_back(2000);
    fly_rc_in.channels.push_back(2000);
    fly_rc_in.channels.push_back(1000);
    fly_rc_in.channels.push_back(1000);
    ros::Rate rate(output_rate);
    while (ros::ok())
    {
        ros::spinOnce();

        pub_fly_rc_in.publish(fly_rc_in);

        rate.sleep();
    }

    return 0;
}
