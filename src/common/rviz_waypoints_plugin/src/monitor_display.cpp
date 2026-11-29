/*
 * @Author       : rxl-wsl-ser 787053789@qq.com
 * @Date         : 2024-04-27 21:46:15
 * @LastEditors  : rxl-wsl-ser 787053789@qq.com
 * @LastEditTime : 2024-04-28 22:22:13
 * @FilePath     : /rviz_plugin/src/rviz_waypoints_plugin/src/monitor_display.cpp
 * @Description  :
 *
 * Copyright (c) 2024 by rxl-wsl-ser, All Rights Reserved.
 */

#include "monitor_display.h"
#include <rviz/display_context.h>
#include <rviz/display.h>
#include <pluginlib/class_list_macros.h>
#include "ui_monitor.h"
#include <rviz/window_manager_interface.h>

namespace monitor_display
{
MonitorDisplay::MonitorDisplay() : Display() {}

MonitorDisplay::~MonitorDisplay()
{
    delete frame_dock_;
}

void MonitorDisplay::onInitialize()
{
    Display::onInitialize();
    panel_ = new MonitorRos();
    rviz::WindowManagerInterface* windowContext = context_->getWindowManager();
    if (windowContext)
    {
        frame_dock_ = windowContext->addPane("monitor", panel_);
        frame_dock_->setIcon(getIcon());
    }
}

PLUGINLIB_EXPORT_CLASS(monitor_display::MonitorDisplay, rviz::Display)
}  // namespace monitor_display