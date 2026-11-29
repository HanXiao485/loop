/*
 * @Author       : rxl-wsl-ser 787053789@qq.com
 * @Date         : 2024-04-24 23:18:54
 * @LastEditors  : rxl-wsl-ser 787053789@qq.com
 * @LastEditTime : 2024-05-19 12:22:17
 * @FilePath     : /ifc_plus/src/common/rviz_waypoints_plugin/src/waypoints_display_ui.cpp
 * @Description  :
 *
 * Copyright (c) 2024 by rxl-wsl-ser, All Rights Reserved.
 */

#include "waypoints_display_ui.h"
#include "Eigen/src/Core/Matrix.h"
#include "mavros_msgs/Waypoint.h"
#include "mavros_msgs/WaypointList.h"
#include "ui_waypoints.h"
#include "ros/ros.h"
#include <iostream>
#include <cmath>
#include <boost/filesystem.hpp>
#include <memory>
#include <ros/package.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf/LinearMath/Matrix3x3.h>
#include <angles/angles.h>
#include <yaml-cpp/yaml.h>
#include <Eigen/Dense>
#include <QTime>
#include <QTimer>
#include <QFileDialog>
#include <QMessageBox>
#include <QTimer>
#include <QComboBox>

#include <cmath>

namespace rviz_waypoints_plugin
{
WaypointsPanelUi::WaypointsPanelUi(VisualizeWaypoints FuncWaypoints, QWidget* Parent /* = nullptr*/)
    : QWidget(Parent), ui_(new Ui::NaviWaypoints()), func_visualize_waypoints_(FuncWaypoints)
//   node_handle_(std::make_unique<ros::NodeHandle>())
{
    // set up the GUI
    ui_->setupUi(this);

    // // widget behaviour
    ui_->label_state->setText("wait~");
    ui_->pushButton_execute->setEnabled(false);
    // ui_->doubleSpinBox_point_span->setRange(-10800.0, 10800.0);  // 3 hours
    // ui_->doubleSpinBox_point_span->setValue(-2.0);
    // ui_->doubleSpinBox_point_span->setSingleStep(0.1);
    // ui_->doubleSpinBox_stop_span->setRange(-10800.0, 10800.0);
    // ui_->doubleSpinBox_stop_span->setValue(2.0);
    // ui_->doubleSpinBox_stop_span->setSingleStep(0.1);
    QStringList header = { "x", "y", "z", "4:yaw", "1:航点动作", "frame", "2:模态" };
    // if (plugins_map_[task_plugin_name_])
    // {
    //     header.push_back("task");
    // }
    ui_->tableWidget_waypoints->setColumnCount(header.size());
    ui_->tableWidget_waypoints->setHorizontalHeaderLabels(header);
    ui_->tableWidget_waypoints->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    ui_->tableWidget_waypoints->setContextMenuPolicy(Qt::CustomContextMenu);
    // ui_->groupBox_waypoints->setTitle(QString("Waypoints (0)"));
    // ui_->comboBox_ns->setInsertPolicy(QComboBox::NoInsert);
    configureNs();
    seq_ = 0;
    // // signals
    QTimer* timer = new QTimer(this);
    connect(timer, SIGNAL(timeout()), this, SLOT(timerUpdata()));
    timer->start(1000);
    connect(ui_->pushButton_add, &QPushButton::clicked, this, [=]() { addButtonClicked(); });
    connect(ui_->pushButton_insert, &QPushButton::clicked, this, [=]() { insertButtonClicked(); });
    connect(ui_->pushButton_remove, &QPushButton::clicked, this, [=]() { removeButtonClicked(); });
    connect(ui_->pushButton_car, &QPushButton::clicked, this,
            [=]()
            {
                ui_->label_state->setText("Executing...");
                waypoints_ros_->pub_explore_car();
                enableUi(false);
            });
    connect(ui_->pushButton_fly, &QPushButton::clicked, this,
            [=]()
            {
                ui_->label_state->setText("Executing...");
                waypoints_ros_->pub_explore_fly();
                enableUi(false);
            });
    connect(ui_->tableWidget_waypoints, &QTableWidget::cellChanged, this,
            [=](int Row, int Column) { visualizeWaypoints(Row); });
    connect(ui_->tableWidget_waypoints, &QTableWidget::currentCellChanged, this,
            [=](int Row, int Column) { visualizeWaypoints(Row); });
    connect(ui_->pushButton_execute, &QPushButton::clicked, this,
            [=]()
            {
                mavros_msgs::WaypointList waypoints_list;
                retrieveWaypoints1(waypoints_list);
                if (waypoints_ros_->waypoints_pub(waypoints_list))
                {
                    ui_->label_state->setText("Executing...");
                    seq_ += 1;
                    enableUi(false);
                }
                else
                {
                    QMessageBox::critical(this, tr("Error"), tr("failed to send goal"));
                    ui_->label_state->setText("Failed to send goal");
                }
            });
}

WaypointsPanelUi::~WaypointsPanelUi()
{
    delete ui_;
}

void WaypointsPanelUi::updateWaypoint(int Index, const geometry_msgs::Pose& Pose)
{
    ui_->tableWidget_waypoints->blockSignals(true);
    ui_->tableWidget_waypoints->setItem(Index, 0,
                                        new QTableWidgetItem(QString::number(Pose.position.x)));
    ui_->tableWidget_waypoints->setItem(Index, 1,
                                        new QTableWidgetItem(QString::number(Pose.position.y)));
    // ui_->tableWidget_waypoints->setItem(Index, 2,
    //                                     new QTableWidgetItem(QString::number(Pose.position.z)));
    ui_->tableWidget_waypoints->setItem(
        Index, 3,
        new QTableWidgetItem(
            QString::number(angles::to_degrees(getYawFromPose(Pose)) * M_PI / 180)));
    ui_->tableWidget_waypoints->blockSignals(false);
}

void WaypointsPanelUi::addButtonClicked()
{
    addWaypoint();
}

void WaypointsPanelUi::addWaypoint()
{
    ui_->tableWidget_waypoints->insertRow(ui_->tableWidget_waypoints->rowCount());

    fillWaypoint(ui_->tableWidget_waypoints->rowCount() - 1, true);

    ui_->groupBox_waypoints->setTitle(QString("Waypoints  ") +
                                      QString::number(ui_->tableWidget_waypoints->rowCount()));

    ui_->tableWidget_waypoints->setCurrentCell(ui_->tableWidget_waypoints->rowCount() - 1, 0);
}

void WaypointsPanelUi::removeButtonClicked()
{
    // then remove item in table
    int highlightRow =
        ui_->tableWidget_waypoints->currentRow() == ui_->tableWidget_waypoints->rowCount() - 1 ?
            ui_->tableWidget_waypoints->rowCount() - 2 :
            ui_->tableWidget_waypoints->currentRow();
    ui_->tableWidget_waypoints->removeRow(ui_->tableWidget_waypoints->currentRow());
    ui_->groupBox_waypoints->setTitle(QString("Waypoints  ") +
                                      QString::number(ui_->tableWidget_waypoints->rowCount()));

    // refreshTasksMap();

    ui_->tableWidget_waypoints->setCurrentCell(highlightRow, 0);

    // visualizeWaypoints(highlightRow);

    if (ui_->tableWidget_waypoints->rowCount() == 0)
    {
        ui_->pushButton_execute->setEnabled(false);
    }
}

void WaypointsPanelUi::insertButtonClicked()
{
    insertWaypoint();
}

void WaypointsPanelUi::insertWaypoint()
{
    ui_->tableWidget_waypoints->insertRow(ui_->tableWidget_waypoints->currentRow());
    fillWaypoint(ui_->tableWidget_waypoints->currentRow() - 1, true);

    // add to map
    // storeItem2Map(ui_->tableWidget_waypoints->currentRow() - 1);
    ui_->groupBox_waypoints->setTitle(QString("Waypoints  ") +
                                      QString::number(ui_->tableWidget_waypoints->currentRow()));

    ui_->tableWidget_waypoints->setCurrentCell(ui_->tableWidget_waypoints->currentRow() - 1, 0);
}

double WaypointsPanelUi::getYawFromPose(const geometry_msgs::Pose& Pose) const
{
    tf::Quaternion quat(Pose.orientation.x, Pose.orientation.y, Pose.orientation.z,
                        Pose.orientation.w);
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    tf::Matrix3x3(quat).getRPY(roll, pitch, yaw);

    return std::isnan(yaw) ? 0.0 : yaw;
}

void WaypointsPanelUi::configureNs()
{
    waypoints_ros_ = std::make_unique<WaypointsRos>();
    ui_->checkBox_current->setEnabled(false);
    // ui_->pushButton_load->setEnabled(false);
    // ui_->pushButton_save->setEnabled(false);
    ui_->pushButton_fly->setEnabled(false);
}

void WaypointsPanelUi::fillWaypoint(int RowIndex,
                                    bool WithCurrent /* = false*/,
                                    const std::vector<double>* Point /* = nullptr*/)
{
    ui_->tableWidget_waypoints->blockSignals(true);

    QComboBox* frame = new QComboBox();
    QComboBox* type = new QComboBox();
    frame->addItems({ "GPS", "MAP" });
    type->addItems({ "车", "飞机" });
    for (int i = 0; i < 4; ++i)
    {
        ui_->tableWidget_waypoints->setItem(RowIndex, i, new QTableWidgetItem("0.0"));
    }
    ui_->tableWidget_waypoints->setItem(RowIndex, 4, new QTableWidgetItem("0"));
    ui_->tableWidget_waypoints->setCellWidget(RowIndex, 5, frame);
    ui_->tableWidget_waypoints->setCellWidget(RowIndex, 6, type);

    ui_->tableWidget_waypoints->blockSignals(false);
    ui_->pushButton_execute->setEnabled(true);
}

void WaypointsPanelUi::retrieveWaypoints1(mavros_msgs::WaypointList& waypoints_list) const
{
    if (ui_->tableWidget_waypoints->rowCount() == 0)
    {
        std::cout << "tableWidget_waypoints is empty~" << std::endl;
        return;
    }
    else
    {
        mavros_msgs::Waypoint waypoint;
        std::cout << "rowCount: " << ui_->tableWidget_waypoints->rowCount() << std::endl;
        for (int i = 0; i < ui_->tableWidget_waypoints->rowCount(); ++i)
        {
            Eigen::Vector4d pose;
            waypoint.x_lat = ui_->tableWidget_waypoints->item(i, 0)->text().toDouble();
            waypoint.y_long = ui_->tableWidget_waypoints->item(i, 1)->text().toDouble();
            waypoint.z_alt = ui_->tableWidget_waypoints->item(i, 2)->text().toDouble();
            waypoint.param4 = ui_->tableWidget_waypoints->item(i, 3)->text().toDouble();
            waypoint.param1 = ui_->tableWidget_waypoints->item(i, 4)->text().toDouble();

            QWidget* widget = ui_->tableWidget_waypoints->cellWidget(i, 5);
            QComboBox* combox = (QComboBox*)widget;
            if (combox->currentText() == "GPS")
                waypoint.frame = 30;
            else
                waypoint.frame = 31;

            widget = ui_->tableWidget_waypoints->cellWidget(i, 6);
            combox = (QComboBox*)widget;
            if (combox->currentText() == "飞机")
                waypoint.param2 = 1;
            else
                waypoint.param2 = 0;

            waypoint.command = 10000;
            waypoints_list.waypoints.push_back(waypoint);
        }
        waypoints_list.current_seq = seq_;
    }
}

void WaypointsPanelUi::retrieveWaypoints(std::vector<geometry_msgs::PoseStamped>& Waypoints) const
{
    for (int i = 0; i < ui_->tableWidget_waypoints->rowCount(); ++i)
    {
        geometry_msgs::PoseStamped pose;
        retrieveWaypoint(i, pose);

        Waypoints.push_back(pose);
    }
}

void WaypointsPanelUi::retrieveWaypoint(int Index, geometry_msgs::PoseStamped& Waypoint) const
{
    Waypoint.pose.position.x = ui_->tableWidget_waypoints->item(Index, 0)->text().toDouble();
    Waypoint.pose.position.y = ui_->tableWidget_waypoints->item(Index, 1)->text().toDouble();
    // Waypoint.pose.position.z = ui_->tableWidget_waypoints->item(Index, 2)->text().toDouble();
    Waypoint.pose.position.z = 5.0;
    tf2::Quaternion orientation;
    orientation.setRPY(
        0.0, 0.0,
        angles::from_degrees(ui_->tableWidget_waypoints->item(Index, 3)->text().toDouble() * 180 /
                             M_PI));

    Waypoint.pose.orientation = tf2::toMsg(orientation);
}

void WaypointsPanelUi::visualizeWaypoints(int Row) const
{
    std::vector<geometry_msgs::PoseStamped> waypoints;
    retrieveWaypoints(waypoints);

    if (func_visualize_waypoints_)
    {
        func_visualize_waypoints_(Row, waypoints);
    }
}

void WaypointsPanelUi::enableUi(bool Flag)
{
    if (Flag)
    {
        if (ui_->tableWidget_waypoints->rowCount() > 0)
        {
            ui_->pushButton_execute->setEnabled(Flag);
        }
    }
    else
    {
        ui_->pushButton_execute->setEnabled(Flag);
    }
    ui_->pushButton_add->setEnabled(Flag);
    ui_->pushButton_insert->setEnabled(Flag);
    ui_->pushButton_remove->setEnabled(Flag);
    ui_->pushButton_car->setEnabled(Flag);
    // ui_->pushButton_fly->setEnabled(Flag);
}

void WaypointsPanelUi::timerUpdata()
{
    if (waypoints_ros_->explore_stop_)
    {
        enableUi(true);
        ui_->label_state->setText("wait...");
        waypoints_ros_->explore_stop_ = false;
        // std::cout << "1" << std::endl;
    }
    if (waypoints_ros_->waypoint_stop_)
    {
        enableUi(true);
        ui_->label_state->setText("wait...");
        waypoints_ros_->waypoint_stop_ = false;
        // std::cout << "2" << std::endl;
    }
}

}  // namespace rviz_waypoints_plugin
