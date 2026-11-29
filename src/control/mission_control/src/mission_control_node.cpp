/*
 * @Author       : nuc 787053789@qq.com
 * @Date         : 2024-03-08 16:54:01
 * @LastEditors  : nuc 787053789@qq.com
 * @LastEditTime : 2024-03-11 18:01:50
 * @FilePath     : /ifc_plus_test/src/mission_control/src/mission_control_node.cpp
 * @Description  :
 *
 * Copyright (c) 2024 by nuc, All Rights Reserved.
 */

#include "mission_control/mission_control.h"
#include <iostream>

using namespace std;
/**
 * @description:
 * @param       {int} argc
 * @param       {char**} argv
 * @return      {*}
 */
int main(int argc, char** argv)
{
    ros::init(argc, argv, "mission_control");
    ROS_INFO_STREAM("mission_control ");
    MissionControl ms;

    return 0;
}
