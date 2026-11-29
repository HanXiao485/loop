/*
 * @Author       : rxl-wsl-ser 787053789@qq.com
 * @Date         : 2024-04-21 22:02:23
 * @LastEditors  : rxl-wsl-ser 787053789@qq.com
 * @LastEditTime : 2024-04-21 23:11:22
 * @FilePath     : /rviz_plugin/src/rviz_waypoints_plugin/src/rviz_waypoints_plugin.h
 * @Description  : WaypointsPanel插件类头文件
 *
 * Copyright (c) 2024 by rxl-wsl-ser, All Rights Reserved.
 */

#pragma once
#include <qobjectdefs.h>
#include <qwidget.h>
#include <rviz/panel.h>
#include <pluginlib/class_loader.hpp>
#include <QTableWidget>
#include <QPushButton>
#include <QVBoxLayout>
#include <QCheckBox>

namespace rviz_waypoints_plugin
{
class WaypointsPanel : public rviz::Panel
{
    Q_OBJECT
public:
    explicit WaypointsPanel(QWidget* parent = 0);
public Q_SLOTS:
protected Q_SLOTS:
protected:
    QTableWidget* poseArray_table_;
    QPushButton *output_add_button_, *output_insert_button_, *output_remove_button_;
    QCheckBox* cycle_checkbox_;
};
}  // namespace rviz_waypoints_plugin
