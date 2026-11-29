/*
 * @Author       : rxl-wsl-ser 787053789@qq.com
 * @Date         : 2024-04-21 22:02:18
 * @LastEditors  : rxl-wsl-ser 787053789@qq.com
 * @LastEditTime : 2024-04-21 23:16:44
 * @FilePath     : /rviz_plugin/src/rviz_waypoints_plugin/src/rviz_waypoints_plugin.cpp
 * @Description  : WaypointsPanel插件类文件
 *
 * Copyright (c) 2024 by rxl-wsl-ser, All Rights Reserved.
 */

#include "rviz_waypoints_plugin.h"
#include <qwidget.h>
#include <QtWidgets/qheaderview.h>

namespace rviz_waypoints_plugin
{
WaypointsPanel::WaypointsPanel(QWidget* parent) : rviz::Panel(parent)
{
    QVBoxLayout* root_layout = new QVBoxLayout;
    poseArray_table_ = new QTableWidget;

    poseArray_table_->clear();
    poseArray_table_->setRowCount(10);
    poseArray_table_->setColumnCount(4);
    poseArray_table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    poseArray_table_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    QStringList pose_header;
    pose_header << "x"
                << "y"
                << "z"
                << "yaw";
    poseArray_table_->setHorizontalHeaderLabels(pose_header);
    // cycle_checkbox_->setCheckState(Qt::Unchecked);

    root_layout->addWidget(poseArray_table_);

    // creat a manipulate layout
    QHBoxLayout* manipulate_layout = new QHBoxLayout;
    output_add_button_ = new QPushButton("添加");
    manipulate_layout->addWidget(output_add_button_);
    output_insert_button_ = new QPushButton("插入");
    manipulate_layout->addWidget(output_insert_button_);
    output_remove_button_ = new QPushButton("删除");
    manipulate_layout->addWidget(output_remove_button_);
    root_layout->addLayout(manipulate_layout);

    root_layout->addWidget(poseArray_table_);

    setLayout(root_layout);
}
}  // namespace rviz_waypoints_plugin

// 声明此类是一个rviz的插件

#include <pluginlib/class_list_macros.h>

PLUGINLIB_EXPORT_CLASS(rviz_waypoints_plugin::WaypointsPanel, rviz::Panel)
