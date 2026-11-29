/*
 * @Author       : rxl-wsl-ser 787053789@qq.com
 * @Date         : 2024-04-27 21:46:37
 * @LastEditors  : rxl-wsl-ser 787053789@qq.com
 * @LastEditTime : 2024-04-28 22:22:31
 * @FilePath     : /rviz_plugin/src/rviz_waypoints_plugin/src/monitor_display.h
 * @Description  :
 *
 * Copyright (c) 2024 by rxl-wsl-ser, All Rights Reserved.
 */

#pragma once
#include <pluginlib/class_loader.hpp>
#include <rviz/display.h>
#include <rviz/panel_dock_widget.h>
#include <QWidget>
#include "monitor_ros.h"

namespace rviz
{
}

namespace monitor_display
{
class MonitorDisplay : public rviz::Display
{
    Q_OBJECT
public:
    explicit MonitorDisplay();
    ~MonitorDisplay();
    void onInitialize() override;

    // private:
    rviz::PanelDockWidget* frame_dock_{nullptr};
    MonitorRos* panel_{nullptr};
};
}  // namespace monitor_display