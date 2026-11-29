/*
 * @Author       : nuc 787053789@qq.com
 * @Date         : 2024-03-11 17:47:12
 * @LastEditors  : rxl-wsl-laptop 787053789@qq.com
 * @LastEditTime : 2024-12-20 17:56:40
 * @FilePath     : waypoints_csv.cpp
 * @Description  :
 *
 * Copyright (c) 2024 by nuc, All Rights Reserved.
 */

#include <fstream>
#include <iostream>
#include <string>
#include "ros/ros.h"
#include <ros/package.h>
#include "mavros_msgs/Waypoint.h"
#include "mavros_msgs/WaypointList.h"
#include "std_msgs/Int8.h"

using namespace std;
ros::Subscriber sub_enter_window;
ros::Publisher pub_waypoints;
mavros_msgs::WaypointList waypointlist;

void printf_waypoints(mavros_msgs::WaypointList& waypointlist)
{
    for (int i = 0; i < waypointlist.waypoints.size(); i++)
    {
        std::cout << "-----------------------------------------" << std::endl;
        std::cout << "frame = " << (int)waypointlist.waypoints[i].frame << std::endl;
        std::cout << "x_lat = " << waypointlist.waypoints[i].x_lat << std::endl;
        std::cout << "y_long = " << waypointlist.waypoints[i].y_long << std::endl;
        std::cout << "z_alt = " << waypointlist.waypoints[i].z_alt << std::endl;
        std::cout << "param1 = " << waypointlist.waypoints[i].param1 << std::endl;
        std::cout << "param4 = " << waypointlist.waypoints[i].param4 << std::endl;
    }
}

void load_CSV(std::vector<std::vector<std::string>>& waypoint_data, std::string fname)
{
    // fname = "waypoint.csv";
    // 以读入方式打开文件
    std::ifstream csv_data(fname, std::ios::in);
    if (!csv_data.is_open())
    {
        std::cout << "Error: opening file fail" << std::endl;
        return;
    }
    else
    {
        std::string line;
        std::vector<std::string> words;  // 声明一个字符串向量
        std::string word;
        // ------------读取数据-----------------
        // 读取标题行
        getline(csv_data, line);
        std::istringstream sin;
        // 按行读取数据
        while (getline(csv_data, line))
        {
            // 清空vector及字符串流,只存当前行的数据
            words.clear();
            sin.clear();
            sin.str(line);
            // 将字符串流sin中的字符读到字符串数组words中，以逗号为分隔符
            while (getline(sin, word, ','))
            {
                words.push_back(word);  // 将每一格中的数据逐个push
            }
            mavros_msgs::Waypoint waypoint;
            waypoint.x_lat = std::stof(words[0]);
            waypoint.y_long = std::stof(words[1]);
            waypoint.z_alt = std::stof(words[2]);
            waypoint.param4 = std::stof(words[3]);
            // waypoint.param1 = std::stof(words[4]);
            waypoint.frame = words[5] == "GPS" ? 30 : 31;
            waypoint.param2 = words[6] == "车" ? 0 : 1;
            waypointlist.waypoints.push_back(waypoint);
            waypoint_data.push_back(words);
        }
        csv_data.close();
    }
    // 打印加载数据
    for (int i = 0; i < (int)waypoint_data.size(); i++)
    {
        std::string str;
        for (int j = 0; j < (int)waypoint_data[i].size(); j++)
        {
            str += waypoint_data[i][j];
            str += ",";
        }
        std::cout << str << std::endl;
    }
    std::cout << "load_CSV" << std::endl;
}

void enter_window_cb(const std_msgs::Int8::ConstPtr& msg)
{
    if (msg->data == 1)
    {
        pub_waypoints.publish(waypointlist);
        std::cout << "pub " << waypointlist.waypoints.size() << " waypoints" << std::endl;
        printf_waypoints(waypointlist);
        std::cout << "#########################################" << std::endl;
    }
}

/**
 * @description:
 * @param       {int} argc
 * @param       {char**} argv
 * @return      {*}
 */
int main(int argc, char** argv)
{
    ros::init(argc, argv, "waypoints_csv");
    cout << "pub  " << endl;

    ros::NodeHandle nh("~");
    sub_enter_window = nh.subscribe("/enter_window", 10, &enter_window_cb);
    pub_waypoints = nh.advertise<mavros_msgs::WaypointList>("/pub_waypoints", 10);
    string file_name;
    nh.param<std::string>("file_name", file_name, "/waypoints/waypoints.csv");
    string fname;
    string path = ros::package::getPath("waypoints_csv");
    std::cout << "path = " << path << std::endl;
    // string path = "/home/rxl/ROS1/ifc_plus/src/control/waypoints_csv";
    fname = path + file_name;
    std::vector<std::vector<std::string>> waypoint_data;
    load_CSV(waypoint_data, fname);

    // ros::Rate rate(10);
    // while (ros::ok())
    // {
    //     pub_waypoints.publish(waypointlist);
    //     rate.sleep();
    // }
    ros::spin();
    return 0;
}
