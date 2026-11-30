/* obstacle_detector_node.cpp (ROS 1)

 * Copyright (C) 2021-2026 SS47816

 * ROS 1 node wrapping the ROS-agnostic obstacle detection pipeline. Topics
 * are set by parameters; all algorithm parameters are exposed through
 * dynamic_reconfigure.

**/

#include <dynamic_reconfigure/server.h>
#include <lidar_obstacle_detector/obstacle_detectorConfig.h>
#include <nav_msgs/OccupancyGrid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pointcloud_detection/SteelBarInfoArray.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/String.h>
#include <tf2_eigen/tf2_eigen.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/MarkerArray.h>

#include <algorithm>
#include <boost/any.hpp>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#ifdef LOD_HAVE_AUTOWARE
#include <autoware_msgs/DetectedObjectArray.h>
#endif

#include "lidar_obstacle_detector/obstacle_detector.hpp"

namespace lidar_obstacle_detector {

namespace {

using PointT = pcl::PointXYZI;
using Config = lidar_obstacle_detector::obstacle_detectorConfig;

std::string anyToString(const boost::any &v) {
  std::ostringstream ss;
  ss.precision(10);
  if (v.type() == typeid(bool)) return boost::any_cast<bool>(v) ? "true" : "false";
  if (v.type() == typeid(int)) return std::to_string(boost::any_cast<int>(v));
  if (v.type() == typeid(double)) {
    ss << boost::any_cast<double>(v);
    return ss.str();
  }
  if (v.type() == typeid(std::string)) return boost::any_cast<std::string>(v);
  throw std::invalid_argument("unsupported dynamic_reconfigure type");
}

geometry_msgs::Pose toPose(const Eigen::Vector3f &center, float yaw) {
  geometry_msgs::Pose pose;
  pose.position.x = center.x();
  pose.position.y = center.y();
  pose.position.z = center.z();
  pose.orientation.z = std::sin(0.5 * yaw);
  pose.orientation.w = std::cos(0.5 * yaw);
  return pose;
}

std_msgs::ColorRGBA rgba(float r, float g, float b, float a) {
  std_msgs::ColorRGBA c;
  c.r = r, c.g = g, c.b = b, c.a = a;
  return c;
}

std_msgs::ColorRGBA idColor(uint32_t id, float alpha) {
  static const std::array<std::array<float, 3>, 8> colors = {{
      {{0.95f, 0.30f, 0.25f}}, {{0.20f, 0.65f, 0.95f}}, {{0.25f, 0.80f, 0.40f}},
      {{0.95f, 0.70f, 0.20f}}, {{0.70f, 0.40f, 0.90f}}, {{0.20f, 0.85f, 0.80f}},
      {{0.95f, 0.45f, 0.70f}}, {{0.75f, 0.75f, 0.25f}},
  }};
  const auto &color = colors[id % colors.size()];
  return rgba(color[0], color[1], color[2], alpha);
}

std_msgs::ColorRGBA classColor(ObjectClass c) {
  switch (c) {
    case ObjectClass::kCar:
      return rgba(0.25f, 0.62f, 1.f, 0.9f);
    case ObjectClass::kTruck:
    case ObjectClass::kConstructionVehicle:
    case ObjectClass::kTrailer:
      return rgba(1.f, 0.6f, 0.15f, 0.9f);
    case ObjectClass::kBus:
      return rgba(1.f, 0.82f, 0.2f, 0.9f);
    case ObjectClass::kPedestrian:
      return rgba(1.f, 0.35f, 0.45f, 0.9f);
    case ObjectClass::kMotorcycle:
    case ObjectClass::kBicycle:
      return rgba(0.3f, 0.9f, 0.5f, 0.9f);
    default:
      return rgba(0.85f, 0.85f, 0.85f, 0.9f);
  }
}

geometry_msgs::Point toPoint(const Eigen::Vector3f &p) {
  geometry_msgs::Point q;
  q.x = p.x(), q.y = p.y(), q.z = p.z();
  return q;
}

}  // namespace

class ObstacleDetectorNode {
 public:
  ObstacleDetectorNode() : private_nh_("~"), tf_listener_(tf_buffer_), reconfigure_(private_nh_) {
    // Topic parameters (names kept from the original ROS 1 node)
    std::string lidar_points_topic, cloud_ground_topic, cloud_clusters_topic, info_topic,
      steel_bar_info_topic, autoware_objects_topic, markers_topic;
    private_nh_.param<std::string>("lidar_points_topic", lidar_points_topic, "/cloud_registered");
    private_nh_.param<std::string>("cloud_ground_topic", cloud_ground_topic,
                                   "obstacle_detector/cloud_ground");
    private_nh_.param<std::string>("cloud_clusters_topic", cloud_clusters_topic,
                                   "obstacle_detector/cloud_clusters");
    private_nh_.param<std::string>("info_topic", info_topic, "/cluster_info");
    private_nh_.param<std::string>("steel_bar_info_topic", steel_bar_info_topic,
                     "/steel_bar_info");
    private_nh_.param<std::string>("autoware_objects_topic", autoware_objects_topic,
                                   "obstacle_detector/objects");
    private_nh_.param<std::string>("markers_topic", markers_topic, "/cluster_boxes");
    std::string occupancy_topic, voxels_topic, pillars_topic;
    private_nh_.param<std::string>("pillars_topic", pillars_topic, "obstacle_detector/pillars");
    private_nh_.param<std::string>("occupancy_topic", occupancy_topic,
                                   "obstacle_detector/occupancy");
    private_nh_.param<std::string>("occupancy_voxels_topic", voxels_topic,
                                   "obstacle_detector/occupancy_voxels");
    private_nh_.param<std::string>("bbox_target_frame", target_frame_, "");
    private_nh_.param<std::string>("tracking_frame", tracking_frame_, "");
    private_nh_.param<double>("tf_timeout", tf_timeout_, 0.1);
    private_nh_.param<double>("planning_search_expand_x", planning_search_expand_x_, 0.0);
    private_nh_.param<double>("planning_search_expand_y", planning_search_expand_y_, 0.0);
    private_nh_.param<int>("planning_accumulation_frames", planning_accumulation_frames_, 1);
    planning_search_expand_x_ = std::max(0.0, planning_search_expand_x_);
    planning_search_expand_y_ = std::max(0.0, planning_search_expand_y_);
    planning_accumulation_frames_ = std::max(1, planning_accumulation_frames_);
    private_nh_.param<std::string>("mesh_uri", mesh_uri_,
                                   "package://lidar_obstacle_detector/meshes/");
    std::string preset;
    private_nh_.param<std::string>("preset", preset, "fast");

    // Seed dynamic_reconfigure with the preset for every parameter that the
    // user did not set explicitly (e.g. in a launch file)
    const PipelineConfig config = PipelineConfig::preset(preset);
    for (const auto &p : parameterTable()) {
      if (private_nh_.hasParam(p.name)) continue;
      const std::string v = getParameter(config, p.name);
      switch (p.type) {
        case ParamInfo::Type::kBool:
          private_nh_.setParam(p.name, v == "true");
          break;
        case ParamInfo::Type::kInt:
          private_nh_.setParam(p.name, std::stoi(v));
          break;
        case ParamInfo::Type::kDouble:
          private_nh_.setParam(p.name, std::stod(v));
          break;
        case ParamInfo::Type::kString:
          private_nh_.setParam(p.name, v);
          break;
      }
    }
    detector_ = std::make_unique<ObstacleDetector<PointT>>(config);
    reconfigure_.setCallback([this](const Config &c, uint32_t) { onReconfigure(c); });

    pub_ground_ = nh_.advertise<sensor_msgs::PointCloud2>(cloud_ground_topic, 1);
    pub_obstacles_ = nh_.advertise<sensor_msgs::PointCloud2>(cloud_clusters_topic, 1);
    pub_occupancy_ = nh_.advertise<nav_msgs::OccupancyGrid>(occupancy_topic, 1);
    pub_voxels_ = nh_.advertise<sensor_msgs::PointCloud2>(voxels_topic, 1);
    pub_pillars_ = nh_.advertise<sensor_msgs::PointCloud2>(pillars_topic, 1);
    pub_markers_ = nh_.advertise<visualization_msgs::MarkerArray>(markers_topic, 1);
    pub_info_ = nh_.advertise<std_msgs::String>(info_topic, 1);
    pub_steel_bar_info_ =
      nh_.advertise<pointcloud_detection::SteelBarInfoArray>(steel_bar_info_topic, 1);
#ifdef LOD_HAVE_AUTOWARE
    pub_autoware_ = nh_.advertise<autoware_msgs::DetectedObjectArray>(autoware_objects_topic, 1);
#else
    if (!autoware_objects_topic.empty())
      ROS_INFO("Built without autoware_msgs: '%s' is not published",
               autoware_objects_topic.c_str());
#endif
    sub_points_ = nh_.subscribe(lidar_points_topic, 1, &ObstacleDetectorNode::onPoints, this);
    ROS_INFO("obstacle_detector started with preset '%s', listening on '%s'", preset.c_str(),
             sub_points_.getTopic().c_str());
  }

 private:
  void onReconfigure(const Config &c) {
    std::lock_guard<std::mutex> lock(mutex_);
    PipelineConfig config = detector_->config();
    try {
      for (const auto &desc : Config::__getParamDescriptions__()) {
        boost::any value;
        desc->getValue(c, value);
        setParameter(&config, desc->name, anyToString(value));
      }
      detector_->setConfig(config);  // may load a network, or fail if it is not built in
    } catch (const std::exception &e) {
      ROS_ERROR("Rejected parameter update: %s", e.what());
      return;
    }
  }

  bool lookup(const std::string &target, const std::string &source, const ros::Time &stamp,
              Eigen::Isometry3f *tf) {
    if (target.empty() || target == source) {
      tf->setIdentity();
      return true;
    }
    try {
      *tf = tf2::transformToEigen(
                tf_buffer_.lookupTransform(target, source, stamp, ros::Duration(tf_timeout_)))
                .cast<float>();
      return true;
    } catch (const tf2::TransformException &) {
      try {
        *tf = tf2::transformToEigen(tf_buffer_.lookupTransform(target, source, ros::Time(0)))
                  .cast<float>();
        ROS_WARN_THROTTLE(5.0, "TF %s <- %s not available at the cloud stamp, using the latest",
                          target.c_str(), source.c_str());
        return true;
      } catch (const tf2::TransformException &e) {
        ROS_WARN_THROTTLE(5.0, "TF %s <- %s unavailable: %s", target.c_str(), source.c_str(),
                          e.what());
        return false;
      }
    }
  }

  void onPoints(const sensor_msgs::PointCloud2::ConstPtr &msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>);
    bool has_intensity = false;
    for (const auto &f : msg->fields) has_intensity |= f.name == "intensity";
    if (has_intensity) {
      pcl::fromROSMsg(*msg, *cloud);
    } else {
      pcl::PointCloud<pcl::PointXYZ> xyz;
      pcl::fromROSMsg(*msg, xyz);
      pcl::copyPointCloud(xyz, *cloud);
    }

    const std::string &sensor_frame = msg->header.frame_id;
    Eigen::Isometry3f tracking_T_sensor;
    const bool have_tracking_tf =
        lookup(tracking_frame_, sensor_frame, msg->header.stamp, &tracking_T_sensor);
    if (!have_tracking_tf) {
      tracking_T_sensor.setIdentity();
      detector_->reset();
      planning_cloud_history_.clear();
    }
    const auto res = detector_->process(cloud, msg->header.stamp.toSec(), tracking_T_sensor);

    // Clouds stay in the lidar frame
    sensor_msgs::PointCloud2 ground, obstacles;
    pcl::toROSMsg(*res.ground, ground);
    pcl::toROSMsg(*res.obstacles, obstacles);
    ground.header = obstacles.header = msg->header;
    pub_ground_.publish(ground);
    pub_obstacles_.publish(obstacles);
    if (pub_occupancy_.getNumSubscribers() > 0 && res.occupancy.width > 0) {
      const auto &g = res.occupancy;
      nav_msgs::OccupancyGrid grid;
      grid.header = msg->header;
      grid.info.map_load_time = msg->header.stamp;
      grid.info.resolution = g.resolution;
      grid.info.width = static_cast<uint32_t>(g.width);
      grid.info.height = static_cast<uint32_t>(g.height);
      grid.info.origin.position.x = g.origin.x();
      grid.info.origin.position.y = g.origin.y();
      grid.info.origin.orientation.w = 1.0;
      grid.data.assign(g.data.begin(), g.data.end());
      pub_occupancy_.publish(grid);
    }
    if (pub_voxels_.getNumSubscribers() > 0) {
      sensor_msgs::PointCloud2 voxels;
      pcl::toROSMsg(*res.occupied_voxels, voxels);
      voxels.header = msg->header;
      pub_voxels_.publish(voxels);
    }
    // 2.5D pillars: cell centre x, y, top z, ground z_min, observed in this scan
    if (pub_pillars_.getNumSubscribers() > 0) {
      sensor_msgs::PointCloud2 pillars;
      pillars.header = msg->header;
      sensor_msgs::PointCloud2Modifier mod(pillars);
      mod.setPointCloud2Fields(
          5, "x", 1, sensor_msgs::PointField::FLOAT32, "y", 1, sensor_msgs::PointField::FLOAT32,
          "z", 1, sensor_msgs::PointField::FLOAT32, "z_min", 1, sensor_msgs::PointField::FLOAT32,
          "observed", 1, sensor_msgs::PointField::FLOAT32);
      mod.resize(res.pillars.size());
      sensor_msgs::PointCloud2Iterator<float> x(pillars, "x"), y(pillars, "y"), z(pillars, "z"),
          z_min(pillars, "z_min"), observed(pillars, "observed");
      for (const auto &p : res.pillars) {
        *x = p.center.x(), *y = p.center.y(), *z = p.z_max, *z_min = p.z_min;
        *observed = p.observed ? 1.f : 0.f;
        ++x, ++y, ++z, ++z_min, ++observed;
      }
      pub_pillars_.publish(pillars);
    }

    // Boxes in bbox_target_frame (falls back to the lidar frame)
    std_msgs::Header header = msg->header;
    Eigen::Isometry3f target_T_sensor;
    if (lookup(target_frame_, sensor_frame, msg->header.stamp, &target_T_sensor)) {
      if (!target_frame_.empty()) header.frame_id = target_frame_;
    } else {
      target_T_sensor.setIdentity();
    }
    publishObjects(res, header, target_T_sensor, tracking_T_sensor);
    updatePlanningCloud(*cloud, tracking_T_sensor);
    publishPlanningGoals(res, header, target_T_sensor, tracking_T_sensor);
    ROS_INFO_THROTTLE(5.0, "%zu obstacles, %.1f ms/frame", res.boxes.size(), res.timings.total);
  }

  // Pillars as cube lists, one per height bin (compact for RViz and recordings)
  static std::vector<visualization_msgs::Marker> pillarMarkers(
      const ObstacleDetector<PointT>::Result &res, const std_msgs::Header &header,
      const Eigen::Isometry3f &target_T_sensor) {
    constexpr float kBin = 0.25f;  // [m]
    constexpr int kBins = 12;
    std::vector<visualization_msgs::Marker> bins(kBins);
    for (int k = 0; k < kBins; ++k) {
      auto &m = bins[k];
      m.header = header;
      m.ns = "pillars";
      m.id = k;
      m.type = visualization_msgs::Marker::CUBE_LIST;
      m.pose.orientation.w = 1.0;
      m.scale.x = m.scale.y = res.pillar_resolution;
      m.scale.z = (k + 1) * kBin;
      const float shade = 0.55f + 0.35f * k / (kBins - 1);  // taller = lighter
      m.color = rgba(0.62f * shade, 0.66f * shade, 0.76f * shade, 0.9f);
    }
    for (const auto &p : res.pillars) {
      const int k =
          std::clamp(static_cast<int>(std::ceil((p.z_max - p.z_min) / kBin)) - 1, 0, kBins - 1);
      const Eigen::Vector3f c = target_T_sensor * Eigen::Vector3f(p.center.x(), p.center.y(),
                                                                  p.z_min + 0.5f * (k + 1) * kBin);
      geometry_msgs::Point q;
      q.x = c.x(), q.y = c.y(), q.z = c.z();
      bins[k].points.push_back(q);
    }
    std::vector<visualization_msgs::Marker> out;
    for (auto &m : bins)
      if (!m.points.empty()) out.push_back(std::move(m));
    return out;
  }

  void publishObjects(const ObstacleDetector<PointT>::Result &res, const std_msgs::Header &header,
                      const Eigen::Isometry3f &target_T_sensor,
                      const Eigen::Isometry3f &tracking_T_sensor) {
    const std::vector<Box> &boxes = res.boxes;
    const Eigen::Matrix3f r_ts = target_T_sensor.rotation();
    const float target_dyaw = std::atan2(r_ts(1, 0), r_ts(0, 0));
    const Eigen::Matrix3f r_target_tracking = r_ts * tracking_T_sensor.rotation().transpose();

    visualization_msgs::MarkerArray markers;
    visualization_msgs::Marker clear;
    clear.header = header;
    clear.action = visualization_msgs::Marker::DELETEALL;
    markers.markers.push_back(clear);
    std::ostringstream info;
    info << "[";
    bool first = true;
#ifdef LOD_HAVE_AUTOWARE
    autoware_msgs::DetectedObjectArray objects;
    objects.header = header;
#endif
    for (const auto &b : boxes) {
      const Eigen::Vector3f center = target_T_sensor * b.center;
      const float yaw = wrapAngle(b.yaw + target_dyaw);
      const geometry_msgs::Pose pose = toPose(center, yaw);
      const Eigen::Vector3f vel =
          r_target_tracking * Eigen::Vector3f(b.velocity.x(), b.velocity.y(), 0.f);

      visualization_msgs::Marker box;
      box.header = header;
      box.ns = "cluster_box";
      box.id = static_cast<int>(b.id);
      box.type = visualization_msgs::Marker::CUBE;
      box.action = visualization_msgs::Marker::ADD;
      box.pose = pose;
      box.scale.x = std::max(b.size.x(), 0.05f);
      box.scale.y = std::max(b.size.y(), 0.05f);
      box.scale.z = std::max(b.size.z(), 0.05f);
      box.color = idColor(b.id, 0.3f);
      box.lifetime = ros::Duration(0.6);
      markers.markers.push_back(box);

      visualization_msgs::Marker text;
      text.header = header;
      text.ns = "cluster_text";
      text.id = static_cast<int>(b.id);
      text.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
      text.pose = pose;
      text.pose.position.z += 0.5 * b.size.z() + 0.05;
      text.scale.z = 0.15;
      text.color = idColor(b.id, 1.0f);
      const float speed = vel.head<2>().norm();
      const std::string state = !b.tracked ? "tentative" : (speed > 0.15f ? "moving" : "static");
      text.text = std::to_string(b.id) + ":" + state;
      text.lifetime = ros::Duration(0.6);
      markers.markers.push_back(text);

      const Eigen::Vector3f half_size = 0.5f * b.size.cwiseMax(Eigen::Vector3f::Constant(0.05f));
      const Eigen::Vector3f min_corner = center - half_size;
      const Eigen::Vector3f max_corner = center + half_size;
      if (!first) info << ",";
      first = false;
      info << "{\"id\":" << b.id << ",\"state\":\"" << state << "\""
           << ",\"center\":[" << center.x() << "," << center.y() << "," << center.z() << "]"
           << ",\"min\":[" << min_corner.x() << "," << min_corner.y() << "," << min_corner.z() << "]"
           << ",\"max\":[" << max_corner.x() << "," << max_corner.y() << "," << max_corner.z() << "]"
           << ",\"count\":0}";

#ifdef LOD_HAVE_AUTOWARE
      autoware_msgs::DetectedObject obj;
      obj.header = header;
      obj.id = b.id;
      obj.label = objectClassName(b.label);
      obj.score = b.score;
      obj.valid = true;
      obj.pose = pose;
      obj.pose_reliable = b.tracked;
      obj.dimensions.x = b.size.x();
      obj.dimensions.y = b.size.y();
      obj.dimensions.z = b.size.z();
      obj.velocity.linear.x = vel.x();
      obj.velocity.linear.y = vel.y();
      obj.velocity_reliable = b.has_velocity;
      objects.objects.push_back(obj);
#endif
    }
    info << "]";
    pub_markers_.publish(markers);
    std_msgs::String info_msg;
    info_msg.data = info.str();
    pub_info_.publish(info_msg);
#ifdef LOD_HAVE_AUTOWARE
    pub_autoware_.publish(objects);
#endif
  }

  void updatePlanningCloud(const pcl::PointCloud<PointT> &cloud,
                           const Eigen::Isometry3f &tracking_T_sensor) {
    pcl::PointCloud<PointT>::Ptr transformed(new pcl::PointCloud<PointT>);
    transformed->points.reserve(cloud.points.size());
    for (const auto &point : cloud.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
      const Eigen::Vector3f position =
          tracking_T_sensor * Eigen::Vector3f(point.x, point.y, point.z);
      PointT output = point;
      output.x = position.x();
      output.y = position.y();
      output.z = position.z();
      transformed->points.push_back(output);
    }
    transformed->width = static_cast<uint32_t>(transformed->points.size());
    transformed->height = 1;
    transformed->is_dense = true;
    planning_cloud_history_.push_back(transformed);
    while (planning_cloud_history_.size() > static_cast<size_t>(planning_accumulation_frames_)) {
      planning_cloud_history_.pop_front();
    }
  }

  void publishPlanningGoals(const ObstacleDetector<PointT>::Result &res,
                            const std_msgs::Header &header,
                            const Eigen::Isometry3f &target_T_sensor,
                            const Eigen::Isometry3f &tracking_T_sensor) {
    pointcloud_detection::SteelBarInfoArray goals;
    goals.header = header;
    const Eigen::Isometry3f target_T_tracking = target_T_sensor * tracking_T_sensor.inverse();
    const Eigen::Matrix3f r_target_tracking =
        target_T_sensor.rotation() * tracking_T_sensor.rotation().transpose();
    const size_t count = res.boxes.size();
    goals.bars.reserve(count);

    for (size_t i = 0; i < count; ++i) {
      const auto &box = res.boxes[i];
      const Eigen::Vector3f box_center = tracking_T_sensor * box.center;
      const Eigen::Vector3f heading = tracking_T_sensor.rotation() *
          Eigen::Vector3f(std::cos(box.yaw), std::sin(box.yaw), 0.f);
      const float box_yaw = std::atan2(heading.y(), heading.x());
      const float half_x = 0.5f * (box.size.x() + planning_search_expand_x_);
      const float half_y = 0.5f * (box.size.y() + planning_search_expand_y_);
      const float cos_yaw = std::cos(box_yaw);
      const float sin_yaw = std::sin(box_yaw);

      bool have_point = false;
      Eigen::Vector3f highest;
      float min_z = std::numeric_limits<float>::max();
      int points_in_column = 0;
      for (const auto &cloud : planning_cloud_history_) {
        for (const auto &point : cloud->points) {
          const float dx = point.x - box_center.x();
          const float dy = point.y - box_center.y();
          const float local_x = cos_yaw * dx + sin_yaw * dy;
          const float local_y = -sin_yaw * dx + cos_yaw * dy;
          if (std::abs(local_x) > half_x || std::abs(local_y) > half_y) continue;

            const Eigen::Vector3f position =
              target_T_tracking * Eigen::Vector3f(point.x, point.y, point.z);
            if (!have_point || position.z() > highest.z()) highest = position;
            min_z = std::min(min_z, position.z());
          have_point = true;
          ++points_in_column;
        }
      }
      if (!have_point) continue;

        const float length = std::max(highest.z() - min_z, 1e-3f);
      const Eigen::Vector3f lower(highest.x(), highest.y(), highest.z() - length);
      const Eigen::Vector3f center = 0.5f * (highest + lower);
      const Eigen::Vector3f velocity =
          r_target_tracking * Eigen::Vector3f(box.velocity.x(), box.velocity.y(), 0.f);
      const float speed = velocity.head<2>().norm();

      pointcloud_detection::SteelBarInfo goal;
      goal.header = header;
      goal.id = static_cast<int32_t>(box.id);
      goal.state = !box.tracked ? "tentative" : (speed > 0.15f ? "moving" : "static");
      goal.center = toPoint(center);
      goal.direction.x = 0.0;
      goal.direction.y = 0.0;
      goal.direction.z = 1.0;
      goal.endpoint_lower = toPoint(lower);
      goal.endpoint_upper = toPoint(highest);
      goal.velocity.x = velocity.x();
      goal.velocity.y = velocity.y();
      goal.velocity.z = velocity.z();
      goal.length = length;
      goal.count = points_in_column;
      goals.bars.push_back(goal);
    }

    pub_steel_bar_info_.publish(goals);
  }

  ros::NodeHandle nh_, private_nh_;
  std::mutex mutex_;
  std::unique_ptr<ObstacleDetector<PointT>> detector_;
  std::string target_frame_, tracking_frame_, mesh_uri_;
  double tf_timeout_, planning_search_expand_x_, planning_search_expand_y_;
  int planning_accumulation_frames_;
  std::deque<pcl::PointCloud<PointT>::Ptr> planning_cloud_history_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  dynamic_reconfigure::Server<Config> reconfigure_;
  ros::Subscriber sub_points_;
    ros::Publisher pub_ground_, pub_obstacles_, pub_markers_, pub_info_, pub_steel_bar_info_,
      pub_occupancy_, pub_voxels_, pub_pillars_;
#ifdef LOD_HAVE_AUTOWARE
  ros::Publisher pub_autoware_;
#endif
};

}  // namespace lidar_obstacle_detector

int main(int argc, char **argv) {
  ros::init(argc, argv, "obstacle_detector_node");
  lidar_obstacle_detector::ObstacleDetectorNode node;
  ros::spin();
  return 0;
}
