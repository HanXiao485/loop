/*
 * @Author       : rxl-wsl-ser 787053789@qq.com
 * @Date         : 2024-04-27 21:46:54
 * @LastEditors  : rxl-wsl-ser 787053789@qq.com
 * @LastEditTime : 2024-04-29 00:03:17
 * @FilePath     : /rviz_plugin/src/rviz_waypoints_plugin/src/monitor_ros.cpp
 * @Description  :
 *
 * Copyright (c) 2024 by rxl-wsl-ser, All Rights Reserved.
 */

#include "monitor_ros.h"
#include "ros/node_handle.h"
#include "ros/time.h"
#include "ui_monitor.h"

#include <QFont>
#include <QTime>
#include <QTimer>
#include <qcombobox.h>
#include <qdatetime.h>
#include "quadrotor_msgs/TakeoffLand.h"
#include "mavros_msgs/CommandLong.h"
#include "mavros_msgs/SetMode.h"
#include "mavros_msgs/CommandBool.h"

namespace monitor_display
{
MonitorRos::MonitorRos(QWidget* Parent) : QWidget(Parent), ui_(new Ui::Monitor())
{

    ui_->setupUi(this);
    // ui_->label_state->setText("未连接");
    // ui_.c
    QStringList qstr = {"",
                        "Manual(手动)",
                        "Stabilized(自稳)",
                        "Altitude(定高)",
                        "Position(位置)",
                        "Offboard(外部)"};
    ui_->comboBox_set_mode->addItems(qstr);

    configure();
    init();

    QTimer* timer = new QTimer(this);
    connect(timer, SIGNAL(timeout()), this, SLOT(timerUpdata()));
    timer->start(1000);
    connect(ui_->pushButton_takeoff, &QPushButton::clicked, this, [=]() { pub_takeoff(); });
    connect(ui_->pushButton_land, &QPushButton::clicked, this, [=]() { pub_land(); });
    connect(ui_->pushButton_window, &QPushButton::clicked, this, [=]() { window(); });
    connect(ui_->pushButton_explore, &QPushButton::clicked, this, [=]() { explore(); });
    connect(ui_->pushButton_reboot_px4, &QPushButton::clicked, this, [=]() { reboot_px4(); });
    connect(ui_->pushButton_arming, &QPushButton::clicked, this, [=]() { arming(); });

    connect(ui_->comboBox_set_mode, &QComboBox::currentTextChanged, this, [=]() { set_mode(); });

}
MonitorRos::~MonitorRos()
{
    delete ui_;
}

void MonitorRos::init()
{
    // nh_=ros::NodeHandle
    sub_state_ = nh_.subscribe("/mavros/state", 10, &MonitorRos::state_cb, this);
    sub_execu_state_ = nh_.subscribe("/mavros/extended_state", 10, &MonitorRos::extended_state_cb, this);
    sub_battery_ = nh_.subscribe("/mavros/battery", 10, &MonitorRos::battery_cb, this);
    pub_takeoff_land_ = nh_.advertise<quadrotor_msgs::TakeoffLand>("/takeoff_land",10);
    srv_cmd_command_ = nh_.serviceClient<mavros_msgs::CommandLong>("/mavros/cmd/command");
    srv_set_mode_ = nh_.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");
    srv_arming_ = nh_.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
}

void MonitorRos::configure() 
{
    flag_connected_ = false;
    ui_->pushButton_window->setEnabled(false);
    ui_->pushButton_explore->setEnabled(false);
    // ui_->comboBox_set_mode->setEnabled(false);
}

void MonitorRos::timerUpdata()
{
    QFont font("Microsoft YaHei", 20, 50);
    QDateTime time = QDateTime::currentDateTime();
    QString str = time.toString("yyyy-MM-dd hh:mm:ss dddd");
    // ui_->label_logo->setFont(font);
    ui_->label_logo->setText(str);
    // ui->text->show();
    detect_disconnection();
    update();
}

void MonitorRos::state_cb(const mavros_msgs::State::ConstPtr &msg)
{
    state_time_ = msg->header.stamp;
    state_ = *msg;
    if (msg->connected) 
    {
        flag_connected_ = true;
    }
    else 
    {
        flag_connected_ = false;
    }
}

void MonitorRos::extended_state_cb(const mavros_msgs::ExtendedState::ConstPtr &msg)
{
    extended_state_ = *msg;
}

void MonitorRos::battery_cb(const sensor_msgs::BatteryState::ConstPtr &msg)
{
    battery_ = *msg;
}

void MonitorRos::pub_takeoff()
{
    quadrotor_msgs::TakeoffLand takeoff;
    takeoff.takeoff_land_cmd = takeoff.TAKEOFF;
    pub_takeoff_land_.publish(takeoff);
}

void MonitorRos::pub_land()
{
    quadrotor_msgs::TakeoffLand land;
    land.takeoff_land_cmd = land.LAND;
    pub_takeoff_land_.publish(land);
}

void MonitorRos::detect_disconnection()
{
    if ((ros::Time::now() - state_time_).toSec() > 2) 
    {
        flag_connected_ = false;
    }
    if (sub_state_.getNumPublishers() == 0) 
    {
        flag_connected_ = false;
    }
}

void MonitorRos::window()
{
    // window code
}

void MonitorRos::explore()
{
    // explore code
}

void MonitorRos::set_mode()
{
    // set mode code
    mavros_msgs::SetMode set_mode;
    if(ui_->comboBox_set_mode->currentIndex() == 1)
    {
        set_mode.request.custom_mode = "MANUAL";
        srv_set_mode_.call(set_mode);
    }
    else if (ui_->comboBox_set_mode->currentIndex() == 2)
    {
        set_mode.request.custom_mode = "STABILIZED";
        srv_set_mode_.call(set_mode);
    }
    else if (ui_->comboBox_set_mode->currentIndex() == 3)
    {
        set_mode.request.custom_mode = "ALTCTL";
        srv_set_mode_.call(set_mode);
    }
    else if (ui_->comboBox_set_mode->currentIndex() == 4)
    {
        set_mode.request.custom_mode = "POSCTL";
        srv_set_mode_.call(set_mode);
    }
    else if (ui_->comboBox_set_mode->currentIndex() == 5)
    {
        set_mode.request.custom_mode = "OFFBOARD";
        srv_set_mode_.call(set_mode);
    }
}

void MonitorRos::update()
{
    if (flag_connected_) 
    {
        ui_->comboBox_set_mode->setEnabled(true);
        ui_->pushButton_reboot_px4->setEnabled(true);
        ui_->connect->setText("已连接");
        if (state_.armed) 
        {
            ui_->label_armed->setText("已解锁");
            // ui_.bu
            ui_->pushButton_arming->setText("上锁");
        }
        else 
        {
            ui_->label_armed->setText("未解锁");
            ui_->pushButton_arming->setText("解锁");
        }
        ui_->label_mode->setText(state_.mode.c_str());

        if (extended_state_.vtol_state==3) 
        {
            ui_->label_modal->setText("飞机模态");
        }
        else if (extended_state_.vtol_state==4) 
        {
            ui_->label_modal->setText("车模态");
        }
        else 
        {
            ui_->label_modal->setText("错误");
        }
        ui_->label_voltage->setText(QString::number(battery_.voltage, 'f', 4));
        ui_->label_current->setText(QString::number(battery_.current, 'f', 4));
    }
    else 
    {
        ui_->connect->setText("未连接");
        ui_->pushButton_arming->setText("未连接");
        ui_->label_armed->setText("");
        ui_->label_mode->setText("");
        ui_->label_modal->setText("");
        ui_->label_voltage->setText("");
        ui_->label_current->setText("");
        ui_->pushButton_reboot_px4->setEnabled(false);
        ui_->pushButton_takeoff->setEnabled(false);
        ui_->pushButton_land->setEnabled(false);
    // ui_->comboBox_set_mode->setEnabled(false);
    }
}

void MonitorRos::reboot_px4()
{
    mavros_msgs::CommandLong reboot_px4;
    reboot_px4.request.broadcast = false;
    reboot_px4.request.command = 246;
    reboot_px4.request.confirmation = true;
    reboot_px4.request.param1 = 1;
    reboot_px4.request.param2 = 0;
    srv_cmd_command_.call(reboot_px4);
}

void MonitorRos::arming()
{
    mavros_msgs::CommandBool arming;
    if (state_.armed) 
    {
        arming.request.value = false;
    }
    else 
    {
        arming.request.value = true;
    }
    srv_arming_.call(arming);
}
}  // namespace monitor_display