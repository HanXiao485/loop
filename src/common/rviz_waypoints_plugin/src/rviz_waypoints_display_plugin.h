/*
 * @Author       : rxl-wsl-ser 787053789@qq.com
 * @Date         : 2024-04-24 22:37:21
 * @LastEditors  : rxl-wsl-ser 787053789@qq.com
 * @LastEditTime : 2024-04-27 18:46:10
 * @FilePath     : /rviz_plugin/src/rviz_waypoints_plugin/src/rviz_waypoints_display_plugin.h
 * @Description  :
 *
 * Copyright (c) 2024 by rxl-wsl-ser, All Rights Reserved.
 */

#pragma once
#include <pluginlib/class_loader.hpp>
#include <rviz/display.h>
#include <rviz/panel_dock_widget.h>
#include <interactive_markers/interactive_marker_server.h>
#include <interactive_markers/tools.h>
#include <rviz/default_plugin/interactive_markers/interactive_marker.h>
#include <QWidget>
#include "waypoints_display_ui.h"

namespace rviz
{
class FloatProperty;
class ColorProperty;
class BoolProperty;
class EnumProperty;
class TfFrameProperty;
class IntProperty;
class FrameManager;
class MovableText;
class RosTopicProperty;
}  // namespace rviz

class QTimer;
class QPushButton;

namespace rviz_waypoints_plugin
{
class WaypointsDisplay : public rviz::Display
{
    Q_OBJECT
public:
    WaypointsDisplay();
    ~WaypointsDisplay() override;

public:
    // overrides from Display
    void onInitialize() override;
    void clearWaypointsLocationsDisplay();
    void visualizeWaypointsLocations(int InteractiveIndex,
                                     const std::vector<geometry_msgs::PoseStamped>& WaypointsPose);

public Q_SLOTS:
private Q_SLOTS:
    void interactiveMarkerProcessFeedback(visualization_msgs::InteractiveMarkerFeedback& Feedback);

protected:
private:
    static visualization_msgs::InteractiveMarker
    make6DOFMarker(const std::string& Name,
                   const geometry_msgs::PoseStamped& Stamped,
                   double Scale);

    static visualization_msgs::InteractiveMarker
    makeEmptyInteractiveMarker(const std::string& Name,
                               const geometry_msgs::PoseStamped& Stamped,
                               double Scale);
    static void addPositionControl(visualization_msgs::InteractiveMarker& IntMarker,
                                   bool OrientationFixed);
    static void addOrientationControl(visualization_msgs::InteractiveMarker& IntMarker,
                                      bool OrientationFixed);

private:
    rviz::PanelDockWidget* frame_dock_{nullptr};
    WaypointsPanelUi* panel_{nullptr};
    std::vector<std::shared_ptr<rviz::InteractiveMarker>> waypoints_marker_;
    rviz::FloatProperty* marker_size_property_;
    rviz::ColorProperty* marker_color_property_;
    rviz::FloatProperty* marker_height_property_;
};
}  // namespace rviz_waypoints_plugin
