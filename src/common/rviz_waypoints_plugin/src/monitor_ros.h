/*
 * @Author       : rxl-wsl-ser 787053789@qq.com
 * @Date         : 2024-04-27 21:46:50
 * @LastEditors  : rxl-wsl-ser 787053789@qq.com
 * @LastEditTime : 2024-04-28 23:57:35
 * @FilePath     : /rviz_plugin/src/rviz_waypoints_plugin/src/monitor_ros.h
 * @Description  :
 *
 * Copyright (c) 2024 by rxl-wsl-ser, All Rights Reserved.
 */

#pragma once
#include "ros/node_handle.h"
#include "ros/publisher.h"
#include "ros/ros.h"
#include <QWidget>
#include "ros/service_client.h"
#include "ros/subscriber.h"
#include "ros/time.h"
#include "ui_monitor.h"
#include <rviz/panel.h>
#include <pluginlib/class_loader.hpp>
#include "mavros_msgs/State.h"
#include "mavros_msgs/ExtendedState.h"
// #include "mavros_msgs/BatteryStatus.h"
#include "sensor_msgs/BatteryState.h"

namespace Ui
{
class Monitor;
}

namespace monitor_display
{
class MonitorRos : public QWidget
{
    Q_OBJECT
public:
    MonitorRos(QWidget* Parent = nullptr);
    ~MonitorRos() override;

    // private:
    void init();
    void configure();
    Ui::Monitor* ui_{nullptr};
    ros::Publisher pub_takeoff_land_;
    ros::Subscriber sub_state_, sub_execu_state_, sub_gps_, sub_battery_;
    ros::ServiceClient srv_arming_, srv_set_mode_, srv_cmd_command_;
    ros::NodeHandle nh_;
    bool flag_connected_{false};

public Q_SLOTS:
    void timerUpdata(void);
    void window();
    void explore();
    void pub_takeoff();
    void pub_land();
    void set_mode();
    void update();
    void reboot_px4();
    void arming();

public:
    void state_cb(const mavros_msgs::State::ConstPtr& msg);
    void extended_state_cb(const mavros_msgs::ExtendedState::ConstPtr& msg);
    void battery_cb(const sensor_msgs::BatteryState::ConstPtr& msg);

    void detect_disconnection();
    mavros_msgs::State state_;
    mavros_msgs::ExtendedState extended_state_;
    sensor_msgs::BatteryState battery_;
    ros::Time state_time_;

    
};
}  // namespace monitor_display