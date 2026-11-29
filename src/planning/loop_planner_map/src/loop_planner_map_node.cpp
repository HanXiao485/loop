#include <ros/ros.h>

#include <geometry_msgs/Point.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Quaternion.h>
#include <geometry_msgs/Vector3.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <mavros_msgs/Waypoint.h>
#include <mavros_msgs/WaypointList.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include <pointcloud_detection_map/SteelBarInfo.h>
#include <pointcloud_detection_map/SteelBarInfoArray.h>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

namespace {

double distance3D(const geometry_msgs::Point& a, const geometry_msgs::Point& b) {
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  const double dz = a.z - b.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

geometry_msgs::Point toPoint(const Eigen::Vector3d& v) {
  geometry_msgs::Point p;
  p.x = v.x();
  p.y = v.y();
  p.z = v.z();
  return p;
}

Eigen::Vector3d toEigen(const geometry_msgs::Point& p) {
  return Eigen::Vector3d(p.x, p.y, p.z);
}

Eigen::Quaterniond toEigen(const geometry_msgs::Quaternion& q) {
  return Eigen::Quaterniond(q.w, q.x, q.y, q.z);
}

geometry_msgs::Quaternion yawToQuaternion(double yaw) {
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  return tf2::toMsg(q);
}

Eigen::Vector3d safeNormalize(const Eigen::Vector3d& v,
                              const Eigen::Vector3d& fallback = Eigen::Vector3d::UnitX()) {
  const double n = v.norm();
  if (!std::isfinite(n) || n < 1e-6) {
    return fallback;
  }
  return v / n;
}

geometry_msgs::Point bezierPoint(const std::vector<geometry_msgs::Point>& cp, double t) {
  const double u = 1.0 - t;
  const double b0 = u * u * u;
  const double b1 = 3.0 * u * u * t;
  const double b2 = 3.0 * u * t * t;
  const double b3 = t * t * t;

  geometry_msgs::Point p;
  p.x = b0 * cp[0].x + b1 * cp[1].x + b2 * cp[2].x + b3 * cp[3].x;
  p.y = b0 * cp[0].y + b1 * cp[1].y + b2 * cp[2].y + b3 * cp[3].y;
  p.z = b0 * cp[0].z + b1 * cp[1].z + b2 * cp[2].z + b3 * cp[3].z;
  return p;
}

geometry_msgs::Point bezierDerivative(const std::vector<geometry_msgs::Point>& cp, double t) {
  const double u = 1.0 - t;
  geometry_msgs::Point p;
  p.x = 3.0 * u * u * (cp[1].x - cp[0].x) +
        6.0 * u * t * (cp[2].x - cp[1].x) +
        3.0 * t * t * (cp[3].x - cp[2].x);
  p.y = 3.0 * u * u * (cp[1].y - cp[0].y) +
        6.0 * u * t * (cp[2].y - cp[1].y) +
        3.0 * t * t * (cp[3].y - cp[2].y);
  p.z = 3.0 * u * u * (cp[1].z - cp[0].z) +
        6.0 * u * t * (cp[2].z - cp[1].z) +
        3.0 * t * t * (cp[3].z - cp[2].z);
  return p;
}

}  // namespace

struct SteelBarTarget {
  pointcloud_detection_map::SteelBarInfo msg;
  std::string frame_id;
};

class LoopPlannerMapNode {
 public:
  LoopPlannerMapNode() : nh_(), pnh_("~"), tf_buffer_(), tf_listener_(tf_buffer_) {
    pnh_.param<std::string>("steel_bar_info_topic", steel_bar_info_topic_, std::string("/steel_bar_info"));
    pnh_.param<std::string>("selected_point_topic", selected_point_topic_, std::string("/clicked_point"));
    pnh_.param<std::string>("image_point_topic", image_point_topic_, std::string("/image_point"));
    pnh_.param<std::string>("odom_topic", odom_topic_, std::string("/Odometry"));
    pnh_.param<std::string>("map_to_odom_topic", map_to_odom_topic_, std::string("/map_to_odom"));
    pnh_.param<std::string>("path_topic", path_topic_, std::string("/loop_planner_map/path"));
    pnh_.param<std::string>("waypoint_topic", waypoint_topic_, std::string("/waypointslist"));
    pnh_.param<std::string>("target_endpoint_topic", target_endpoint_topic_, std::string("/loop_planner_map/target_endpoint_upper"));
    pnh_.param<std::string>("selected_bar_info_topic", selected_bar_info_topic_, std::string("/loop_planner_map/selected_steel_bar_info"));
    pnh_.param<std::string>("marker_topic", marker_topic_, std::string("/loop_planner_map/markers"));
    pnh_.param<std::string>("path_frame_id", path_frame_id_, std::string("map"));

    pnh_.param<int>("sample_count", sample_count_, 40);
    pnh_.param<double>("tf_timeout", tf_timeout_, 0.1);
    pnh_.param<bool>("publish_debug_marker", publish_debug_marker_, true);
    pnh_.param<double>("start_tangent_length_ratio", start_tangent_length_ratio_, 0.25);
    pnh_.param<double>("start_tangent_length_max", start_tangent_length_max_, 2.0);
    pnh_.param<double>("end_tangent_length_ratio", end_tangent_length_ratio_, 0.35);
    pnh_.param<double>("end_tangent_length_max", end_tangent_length_max_, 1.5);
    pnh_.param<double>("steel_bar_distance_weight", steel_bar_distance_weight_, 1.0);
    pnh_.param<double>("endpoint_distance_weight", endpoint_distance_weight_, 0.5);
    pnh_.param<bool>("allow_clicked_point", allow_clicked_point_, true);
    pnh_.param<bool>("publish_waypointslist", publish_waypointslist_, true);
    pnh_.param<double>("goal_position_bias_x", goal_position_bias_x_, 0.0);
    pnh_.param<double>("goal_position_bias_y", goal_position_bias_y_, 0.0);
    pnh_.param<double>("goal_position_bias_z", goal_position_bias_z_, 0.0);

    sample_count_ = std::max(2, sample_count_);
    tf_timeout_ = std::max(0.0, tf_timeout_);

    path_pub_ = nh_.advertise<nav_msgs::Path>(path_topic_, 1, true);
    waypoint_pub_ = nh_.advertise<mavros_msgs::WaypointList>(waypoint_topic_, 1, true);
    target_endpoint_pub_ = nh_.advertise<geometry_msgs::PointStamped>(target_endpoint_topic_, 1, true);
    selected_bar_pub_ = nh_.advertise<geometry_msgs::PointStamped>(selected_bar_info_topic_, 1, true);
    marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>(marker_topic_, 1, true);

    odom_sub_ = nh_.subscribe(odom_topic_, 10, &LoopPlannerMapNode::odomCallback, this);
    map_to_odom_sub_ = nh_.subscribe(map_to_odom_topic_, 10, &LoopPlannerMapNode::mapToOdomCallback, this);
    steel_bar_sub_ = nh_.subscribe(steel_bar_info_topic_, 10, &LoopPlannerMapNode::steelBarCallback, this);
    if (allow_clicked_point_) {
      selected_point_sub_ = nh_.subscribe(selected_point_topic_, 10, &LoopPlannerMapNode::selectedPointCallback, this);
    }
    image_point_sub_ = nh_.subscribe(image_point_topic_, 10, &LoopPlannerMapNode::selectedPointCallback, this);

    ROS_INFO("[loop_planner_map] steel_bar_info_topic=%s", steel_bar_info_topic_.c_str());
    ROS_INFO("[loop_planner_map] selected_point_topic=%s", selected_point_topic_.c_str());
    ROS_INFO("[loop_planner_map] image_point_topic=%s", image_point_topic_.c_str());
    ROS_INFO("[loop_planner_map] path_topic=%s", path_topic_.c_str());
    ROS_INFO("[loop_planner_map] waypoint_topic=%s", waypoint_topic_.c_str());
    ROS_INFO("[loop_planner_map] map_to_odom_topic=%s", map_to_odom_topic_.c_str());
    ROS_INFO("[loop_planner_map] goal_position_bias=(%.3f, %.3f, %.3f)",
             goal_position_bias_x_, goal_position_bias_y_, goal_position_bias_z_);
  }

 private:
  static Eigen::Isometry3d poseToIso(const geometry_msgs::Pose& pose) {
    Eigen::Isometry3d iso = Eigen::Isometry3d::Identity();
    const Eigen::Quaterniond q(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
    const Eigen::Quaterniond q_safe = (q.norm() < 1e-6) ? Eigen::Quaterniond::Identity() : q.normalized();
    iso.linear() = q_safe.toRotationMatrix();
    iso.translation() = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
    return iso;
  }

  bool transformPointViaMapOdom(const geometry_msgs::PointStamped& input,
                                const std::string& target_frame,
                                geometry_msgs::PointStamped& output) const {
    const std::string map_frame = path_frame_id_.empty() ? std::string("map") : path_frame_id_;
    if (current_odom_frame_.empty()) {
      return false;
    }

    if (!((input.header.frame_id == map_frame && target_frame == current_odom_frame_) ||
          (input.header.frame_id == current_odom_frame_ && target_frame == map_frame))) {
      return false;
    }

    Eigen::Isometry3d map_to_odom = Eigen::Isometry3d::Identity();
    if (have_map_to_odom_) {
      map_to_odom = map_to_odom_;
    }

    Eigen::Vector3d p(input.point.x, input.point.y, input.point.z);
    Eigen::Vector3d p_out = p;
    if (input.header.frame_id == map_frame && target_frame == current_odom_frame_) {
      p_out = map_to_odom.inverse() * p;
    } else if (input.header.frame_id == current_odom_frame_ && target_frame == map_frame) {
      p_out = map_to_odom * p;
    }

    output = input;
    output.header.frame_id = target_frame;
    output.point.x = p_out.x();
    output.point.y = p_out.y();
    output.point.z = p_out.z();

    if (!have_map_to_odom_) {
      ROS_WARN_THROTTLE(2.0, "[loop_planner_map] /map_to_odom not received, use identity transform");
    }
    return true;
  }

  bool transformPoseViaMapOdom(const geometry_msgs::PoseStamped& input,
                               const std::string& target_frame,
                               geometry_msgs::PoseStamped& output) const {
    const std::string map_frame = path_frame_id_.empty() ? std::string("map") : path_frame_id_;
    if (current_odom_frame_.empty()) {
      return false;
    }

    if (!((input.header.frame_id == map_frame && target_frame == current_odom_frame_) ||
          (input.header.frame_id == current_odom_frame_ && target_frame == map_frame))) {
      return false;
    }

    Eigen::Isometry3d map_to_odom = Eigen::Isometry3d::Identity();
    if (have_map_to_odom_) {
      map_to_odom = map_to_odom_;
    }

    const Eigen::Isometry3d t_in = poseToIso(input.pose);
    Eigen::Isometry3d t_out = t_in;
    if (input.header.frame_id == map_frame && target_frame == current_odom_frame_) {
      t_out = map_to_odom.inverse() * t_in;
    } else if (input.header.frame_id == current_odom_frame_ && target_frame == map_frame) {
      t_out = map_to_odom * t_in;
    }

    output = input;
    output.header.frame_id = target_frame;
    output.pose.position.x = t_out.translation().x();
    output.pose.position.y = t_out.translation().y();
    output.pose.position.z = t_out.translation().z();
    const Eigen::Quaterniond q_out(t_out.linear());
    output.pose.orientation.x = q_out.x();
    output.pose.orientation.y = q_out.y();
    output.pose.orientation.z = q_out.z();
    output.pose.orientation.w = q_out.w();

    if (!have_map_to_odom_) {
      ROS_WARN_THROTTLE(2.0, "[loop_planner_map] /map_to_odom not received, use identity transform");
    }
    return true;
  }

  void odomCallback(const nav_msgs::OdometryConstPtr& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_odom_ = *msg;
    current_odom_frame_ = msg->header.frame_id;
    have_odom_ = true;
    tryPublishPathLocked();
  }

  void mapToOdomCallback(const nav_msgs::OdometryConstPtr& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    map_to_odom_ = poseToIso(msg->pose.pose);
    have_map_to_odom_ = true;
  }

  void steelBarCallback(const pointcloud_detection_map::SteelBarInfoArrayConstPtr& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_bars_.clear();
    latest_bars_.reserve(msg->bars.size());
    for (const auto& bar : msg->bars) {
      SteelBarTarget target;
      target.msg = bar;
      target.frame_id = msg->header.frame_id;
      latest_bars_.push_back(target);
    }
    have_bars_ = !latest_bars_.empty();
    tryPublishPathLocked();
  }

  void selectedPointCallback(const geometry_msgs::PointStampedConstPtr& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_selected_point_ = *msg;
    have_selected_point_ = true;
    tryPublishPathLocked();
  }

  bool transformPoseToFrame(const geometry_msgs::PoseStamped& input,
                            const std::string& target_frame,
                            geometry_msgs::PoseStamped& output) const {
    if (input.header.frame_id.empty() || target_frame.empty() || input.header.frame_id == target_frame) {
      output = input;
      output.header.frame_id = target_frame.empty() ? input.header.frame_id : target_frame;
      return true;
    }

    if (transformPoseViaMapOdom(input, target_frame, output)) {
      return true;
    }

    try {
      output = tf_buffer_.transform(input, target_frame, ros::Duration(tf_timeout_));
      return true;
    } catch (const tf2::TransformException& ex) {
      ROS_WARN_THROTTLE(2.0, "[loop_planner_map] TF transform failed from %s to %s: %s",
                        input.header.frame_id.c_str(), target_frame.c_str(), ex.what());
      return false;
    }
  }

  bool transformPointToFrame(const geometry_msgs::PointStamped& input,
                             const std::string& target_frame,
                             geometry_msgs::PointStamped& output) const {
    if (input.header.frame_id.empty() || target_frame.empty() || input.header.frame_id == target_frame) {
      output = input;
      output.header.frame_id = target_frame.empty() ? input.header.frame_id : target_frame;
      return true;
    }

    if (transformPointViaMapOdom(input, target_frame, output)) {
      return true;
    }

    try {
      output = tf_buffer_.transform(input, target_frame, ros::Duration(tf_timeout_));
      return true;
    } catch (const tf2::TransformException& ex) {
      ROS_WARN_THROTTLE(2.0, "[loop_planner_map] TF transform failed from %s to %s: %s",
                        input.header.frame_id.c_str(), target_frame.c_str(), ex.what());
      return false;
    }
  }

  bool transformBarToFrame(const SteelBarTarget& bar,
                           const std::string& target_frame,
                           geometry_msgs::Point& center_out,
                           geometry_msgs::Point& endpoint_upper_out,
                           Eigen::Vector3d& direction_out,
                           double& length_out) const {
    geometry_msgs::PointStamped center;
    center.header.frame_id = bar.frame_id;
    center.point = bar.msg.center;

    geometry_msgs::PointStamped endpoint_upper;
    endpoint_upper.header.frame_id = bar.frame_id;
    endpoint_upper.point = bar.msg.endpoint_upper;

    geometry_msgs::PointStamped center_tf;
    geometry_msgs::PointStamped endpoint_upper_tf;
    if (!transformPointToFrame(center, target_frame, center_tf) ||
        !transformPointToFrame(endpoint_upper, target_frame, endpoint_upper_tf)) {
      return false;
    }

    geometry_msgs::PointStamped direction_pt = center;
    direction_pt.point.x += bar.msg.direction.x;
    direction_pt.point.y += bar.msg.direction.y;
    direction_pt.point.z += bar.msg.direction.z;
    geometry_msgs::PointStamped direction_tf;
    if (!transformPointToFrame(direction_pt, target_frame, direction_tf)) {
      return false;
    }

    center_out = center_tf.point;
    endpoint_upper_out = endpoint_upper_tf.point;
    direction_out = safeNormalize(toEigen(direction_tf.point) - toEigen(center_tf.point), Eigen::Vector3d::UnitZ());
    if (direction_out.z() < 0.0) {
      direction_out = -direction_out;
    }
    length_out = bar.msg.length;
    return true;
  }

  std::vector<geometry_msgs::Point> buildControlPoints(const geometry_msgs::Point& start,
                                                       const geometry_msgs::Point& goal,
                                                       const Eigen::Vector3d& start_forward,
                                                       const Eigen::Vector3d& end_tangent) const {
    std::vector<geometry_msgs::Point> cp;
    cp.reserve(4);

    const double total_distance = distance3D(start, goal);
    const double start_tangent_length = std::min(start_tangent_length_max_,
                                                 std::max(0.15, start_tangent_length_ratio_ * total_distance));
    const double end_tangent_length = std::min(end_tangent_length_max_,
                                               std::max(0.15, end_tangent_length_ratio_ * total_distance));

    const Eigen::Vector3d p0 = toEigen(start);
    const Eigen::Vector3d p3 = toEigen(goal);
    const Eigen::Vector3d p1 = p0 + start_forward * start_tangent_length;
    const Eigen::Vector3d p2 = p3 - end_tangent * end_tangent_length;

    cp.push_back(toPoint(p0));
    cp.push_back(toPoint(p1));
    cp.push_back(toPoint(p2));
    cp.push_back(toPoint(p3));
    return cp;
  }

  nav_msgs::Path buildPath(const geometry_msgs::PoseStamped& start,
                           const geometry_msgs::PointStamped& goal,
                           const Eigen::Vector3d& start_forward,
                           const Eigen::Vector3d& end_tangent) const {
    nav_msgs::Path path;
    path.header.frame_id = start.header.frame_id;
    path.header.stamp = ros::Time::now();

    const std::vector<geometry_msgs::Point> cp =
        buildControlPoints(start.pose.position, goal.point, start_forward, end_tangent);

    for (int i = 0; i < sample_count_; ++i) {
      const double t = (sample_count_ == 1) ? 0.0 : static_cast<double>(i) / static_cast<double>(sample_count_ - 1);
      const geometry_msgs::Point sampled = bezierPoint(cp, t);
      const geometry_msgs::Point tangent = bezierDerivative(cp, t);
      const double yaw = (std::fabs(tangent.x) + std::fabs(tangent.y) > 1e-9) ? std::atan2(tangent.y, tangent.x) : 0.0;

      geometry_msgs::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position = sampled;
      pose.pose.orientation = yawToQuaternion(yaw);
      path.poses.push_back(pose);
    }

    return path;
  }

  int chooseBestBarIndex(const geometry_msgs::PointStamped& selected_in_frame,
                         const std::vector<SteelBarTarget>& bars,
                         std::vector<geometry_msgs::Point>* transformed_centers,
                         std::vector<geometry_msgs::Point>* transformed_upper,
                         std::vector<Eigen::Vector3d>* transformed_dir,
                         std::vector<double>* transformed_len,
                         const std::string& target_frame) const {
    int best_index = -1;
    double best_score = std::numeric_limits<double>::max();

    transformed_centers->clear();
    transformed_upper->clear();
    transformed_dir->clear();
    transformed_len->clear();
    transformed_centers->reserve(bars.size());
    transformed_upper->reserve(bars.size());
    transformed_dir->reserve(bars.size());
    transformed_len->reserve(bars.size());

    for (std::size_t i = 0; i < bars.size(); ++i) {
      geometry_msgs::Point center;
      geometry_msgs::Point endpoint_upper;
      Eigen::Vector3d direction = Eigen::Vector3d::UnitZ();
      double length = 0.0;
      if (!transformBarToFrame(bars[i], target_frame, center, endpoint_upper, direction, length)) {
        transformed_centers->push_back(geometry_msgs::Point());
        transformed_upper->push_back(geometry_msgs::Point());
        transformed_dir->push_back(Eigen::Vector3d::UnitZ());
        transformed_len->push_back(0.0);
        continue;
      }

      transformed_centers->push_back(center);
      transformed_upper->push_back(endpoint_upper);
      transformed_dir->push_back(direction);
      transformed_len->push_back(length);

      const double d_center = distance3D(selected_in_frame.point, center);
      const double d_endpoint = distance3D(selected_in_frame.point, endpoint_upper);
      const double score = steel_bar_distance_weight_ * d_center + endpoint_distance_weight_ * d_endpoint;
      if (score < best_score) {
        best_score = score;
        best_index = static_cast<int>(i);
      }
    }

    return best_index;
  }

  void publishMarkers(const nav_msgs::Path& path,
                      const geometry_msgs::PointStamped& goal) {
    if (!publish_debug_marker_) {
      return;
    }

    visualization_msgs::MarkerArray marker_array;

    visualization_msgs::Marker delete_all;
    delete_all.header = goal.header;
    delete_all.action = visualization_msgs::Marker::DELETEALL;
    marker_array.markers.push_back(delete_all);

    visualization_msgs::Marker goal_marker;
    goal_marker.header = goal.header;
    goal_marker.ns = "loop_planner_map_goal";
    goal_marker.id = 0;
    goal_marker.type = visualization_msgs::Marker::SPHERE;
    goal_marker.action = visualization_msgs::Marker::ADD;
    goal_marker.pose.position = goal.point;
    goal_marker.pose.orientation.w = 1.0;
    goal_marker.scale.x = 0.25;
    goal_marker.scale.y = 0.25;
    goal_marker.scale.z = 0.25;
    goal_marker.color.r = 1.0f;
    goal_marker.color.g = 0.4f;
    goal_marker.color.b = 0.0f;
    goal_marker.color.a = 0.95f;
    marker_array.markers.push_back(goal_marker);

    visualization_msgs::Marker path_marker;
    path_marker.header = path.header;
    path_marker.ns = "loop_planner_map_path";
    path_marker.id = 1;
    path_marker.type = visualization_msgs::Marker::LINE_STRIP;
    path_marker.action = visualization_msgs::Marker::ADD;
    path_marker.scale.x = 0.05;
    path_marker.color.r = 0.0f;
    path_marker.color.g = 0.9f;
    path_marker.color.b = 1.0f;
    path_marker.color.a = 1.0f;
    for (const auto& pose : path.poses) {
      path_marker.points.push_back(pose.pose.position);
    }
    marker_array.markers.push_back(path_marker);

    marker_pub_.publish(marker_array);
  }

  mavros_msgs::WaypointList buildWaypointList(const nav_msgs::Path& path) const {
    mavros_msgs::WaypointList waypoint_list;
    waypoint_list.waypoints.reserve(path.poses.size());

    for (std::size_t i = 0; i < path.poses.size(); ++i) {
      const auto& pose = path.poses[i];
      mavros_msgs::Waypoint wp;
      wp.frame = 31;
      wp.command = 10000;
      wp.is_current = (i == 0);
      wp.autocontinue = false;
      wp.param1 = 0.0;
      wp.param2 = 1.0;
      wp.param3 = 0.0;
      wp.param4 = tf2::getYaw(pose.pose.orientation);
      wp.x_lat = pose.pose.position.x;
      wp.y_long = pose.pose.position.y;
      wp.z_alt = pose.pose.position.z;
      waypoint_list.waypoints.push_back(wp);
    }

    return waypoint_list;
  }

  nav_msgs::Path buildPathFromWaypointList(const mavros_msgs::WaypointList& waypoint_list,
                                           const std::string& frame_id) const {
    nav_msgs::Path path;
    path.header.frame_id = frame_id;
    path.header.stamp = ros::Time::now();
    path.poses.reserve(waypoint_list.waypoints.size());

    for (const auto& wp : waypoint_list.waypoints) {
      geometry_msgs::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position.x = wp.x_lat;
      pose.pose.position.y = wp.y_long;
      pose.pose.position.z = wp.z_alt;
      pose.pose.orientation = yawToQuaternion(wp.param4);
      path.poses.push_back(pose);
    }

    return path;
  }

  bool shouldPublishWaypointList(const geometry_msgs::PointStamped& raw_goal) const {
    if (!have_last_published_goal_) {
      return true;
    }

    if (raw_goal.header.frame_id != last_published_goal_.header.frame_id) {
      return true;
    }

    const double dx = raw_goal.point.x - last_published_goal_.point.x;
    const double dy = raw_goal.point.y - last_published_goal_.point.y;
    const double dz = raw_goal.point.z - last_published_goal_.point.z;
    constexpr double kGoalPublishEpsilon = 1e-3;
    return (dx * dx + dy * dy + dz * dz) > (kGoalPublishEpsilon * kGoalPublishEpsilon);
  }

  void tryPublishPathLocked() {
    if (!have_odom_ || !have_bars_ || !have_selected_point_) {
      return;
    }

    geometry_msgs::PoseStamped start;
    start.header = latest_odom_.header;
    start.pose = latest_odom_.pose.pose;

    const std::string planning_frame = current_odom_frame_.empty() ? latest_odom_.header.frame_id : current_odom_frame_;
    if (planning_frame.empty()) {
      ROS_WARN_THROTTLE(2.0, "[loop_planner_map] odom frame is empty");
      return;
    }

    geometry_msgs::PoseStamped start_in_frame;
    if (!transformPoseToFrame(start, planning_frame, start_in_frame)) {
      return;
    }

    geometry_msgs::PointStamped selected_in_frame;
    if (!transformPointToFrame(latest_selected_point_, planning_frame, selected_in_frame)) {
      return;
    }

    std::vector<geometry_msgs::Point> centers;
    std::vector<geometry_msgs::Point> upper;
    std::vector<Eigen::Vector3d> dirs;
    std::vector<double> lengths;
    const int idx = chooseBestBarIndex(selected_in_frame, latest_bars_, &centers, &upper, &dirs, &lengths, planning_frame);
    if (idx < 0) {
      ROS_WARN_THROTTLE(2.0, "[loop_planner_map] cannot select valid target steel bar");
      return;
    }

    geometry_msgs::PointStamped endpoint_upper;
    endpoint_upper.header = selected_in_frame.header;
    endpoint_upper.point = upper[static_cast<std::size_t>(idx)];

    geometry_msgs::PointStamped raw_endpoint_upper = endpoint_upper;

    endpoint_upper.point.x += goal_position_bias_x_;
    endpoint_upper.point.y += goal_position_bias_y_;
    endpoint_upper.point.z += goal_position_bias_z_;

    const Eigen::Quaterniond start_q = toEigen(start_in_frame.pose.orientation);
    const Eigen::Vector3d start_forward = safeNormalize(start_q * Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitX());
    const Eigen::Vector3d end_tangent = -safeNormalize(dirs[static_cast<std::size_t>(idx)], Eigen::Vector3d::UnitZ());

    const nav_msgs::Path path = buildPath(start_in_frame, endpoint_upper, start_forward, end_tangent);
    if (path.poses.empty()) {
      ROS_WARN_THROTTLE(2.0, "[loop_planner_map] generated empty path");
      return;
    }

    const mavros_msgs::WaypointList waypoint_list = buildWaypointList(path);
    if (publish_waypointslist_ && shouldPublishWaypointList(raw_endpoint_upper)) {
      waypoint_pub_.publish(waypoint_list);
      last_published_waypoint_list_ = waypoint_list;
      have_last_published_waypoint_list_ = true;
      last_published_goal_ = raw_endpoint_upper;
      have_last_published_goal_ = true;
    } else if (publish_waypointslist_) {
      ROS_DEBUG_THROTTLE(2.0, "[loop_planner_map] waypoint list unchanged, skip republish");
    }

    nav_msgs::Path path_to_visualize = path;
    if (publish_waypointslist_ && have_last_published_waypoint_list_) {
      path_to_visualize = buildPathFromWaypointList(last_published_waypoint_list_, planning_frame);
    }

    path_pub_.publish(path_to_visualize);

    geometry_msgs::PointStamped selected_bar_point;
    selected_bar_point.header = endpoint_upper.header;
    selected_bar_point.header.stamp = ros::Time::now();
    selected_bar_point.point = endpoint_upper.point;
    selected_bar_pub_.publish(selected_bar_point);

    target_endpoint_pub_.publish(endpoint_upper);
    publishMarkers(path_to_visualize, endpoint_upper);

    ROS_INFO_THROTTLE(2.0,
                      "[loop_planner_map] selected bar id=%d endpoint_upper=(%.2f, %.2f, %.2f) path_points=%zu",
                      latest_bars_[static_cast<std::size_t>(idx)].msg.id,
                      endpoint_upper.point.x,
                      endpoint_upper.point.y,
                      endpoint_upper.point.z,
                      path.poses.size());
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber odom_sub_;
  ros::Subscriber map_to_odom_sub_;
  ros::Subscriber steel_bar_sub_;
  ros::Subscriber selected_point_sub_;
  ros::Subscriber image_point_sub_;
  ros::Publisher path_pub_;
  ros::Publisher waypoint_pub_;
  ros::Publisher target_endpoint_pub_;
  ros::Publisher selected_bar_pub_;
  ros::Publisher marker_pub_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  std::mutex mutex_;
  nav_msgs::Odometry latest_odom_;
  std::vector<SteelBarTarget> latest_bars_;
  geometry_msgs::PointStamped latest_selected_point_;
  mavros_msgs::WaypointList last_published_waypoint_list_;
  Eigen::Isometry3d map_to_odom_ = Eigen::Isometry3d::Identity();
  geometry_msgs::PointStamped last_published_goal_;

  std::string steel_bar_info_topic_;
  std::string selected_point_topic_;
  std::string image_point_topic_;
  std::string odom_topic_;
  std::string map_to_odom_topic_;
  std::string path_topic_;
  std::string waypoint_topic_;
  std::string target_endpoint_topic_;
  std::string selected_bar_info_topic_;
  std::string marker_topic_;
  std::string path_frame_id_;

  int sample_count_ = 40;
  double tf_timeout_ = 0.1;
  bool publish_debug_marker_ = true;
  double start_tangent_length_ratio_ = 0.25;
  double start_tangent_length_max_ = 2.0;
  double end_tangent_length_ratio_ = 0.35;
  double end_tangent_length_max_ = 1.5;
  double steel_bar_distance_weight_ = 1.0;
  double endpoint_distance_weight_ = 0.5;
  bool allow_clicked_point_ = true;
  bool publish_waypointslist_ = true;
  double goal_position_bias_x_ = 0.0;
  double goal_position_bias_y_ = 0.0;
  double goal_position_bias_z_ = 0.0;

  bool have_odom_ = false;
  bool have_bars_ = false;
  bool have_selected_point_ = false;
  bool have_last_published_waypoint_list_ = false;
  bool have_map_to_odom_ = false;
  bool have_last_published_goal_ = false;
  std::string current_odom_frame_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "loop_planner_map");
  LoopPlannerMapNode node;
  ros::spin();
  return 0;
}
