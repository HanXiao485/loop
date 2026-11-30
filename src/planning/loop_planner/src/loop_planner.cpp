#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/Quaternion.h>
#include <geometry_msgs/Vector3.h>
#include <geometry_msgs/PointStamped.h>
#include <std_msgs/Int32.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <pointcloud_detection/SteelBarInfoArray.h>

#include <Eigen/Dense>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

namespace {

// ===== 几何辅助工具函数 =====
// 将底层点/四元数运算集中管理，便于下方规划逻辑聚焦在行为本身，
// 避免被消息字段读写细节干扰。

geometry_msgs::Point makePoint(double x, double y, double z) {
  geometry_msgs::Point point;
  point.x = x;
  point.y = y;
  point.z = z;
  return point;
}

double distance3D(const geometry_msgs::Point& a, const geometry_msgs::Point& b) {
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  const double dz = a.z - b.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

geometry_msgs::Point lerpPoint(const geometry_msgs::Point& a,
                               const geometry_msgs::Point& b,
                               double t) {
  return makePoint(a.x + (b.x - a.x) * t,
                   a.y + (b.y - a.y) * t,
                   a.z + (b.z - a.z) * t);
}

geometry_msgs::Quaternion yawToQuaternion(double yaw) {
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  return tf2::toMsg(q);
}

geometry_msgs::Point bezierPoint(const std::vector<geometry_msgs::Point>& control_points,
                                 double t) {
  // 四控制点三次 Bezier 曲线插值。
  const double u = 1.0 - t;
  const double b0 = u * u * u;
  const double b1 = 3.0 * u * u * t;
  const double b2 = 3.0 * u * t * t;
  const double b3 = t * t * t;

  geometry_msgs::Point point;
  point.x = b0 * control_points[0].x + b1 * control_points[1].x + b2 * control_points[2].x + b3 * control_points[3].x;
  point.y = b0 * control_points[0].y + b1 * control_points[1].y + b2 * control_points[2].y + b3 * control_points[3].y;
  point.z = b0 * control_points[0].z + b1 * control_points[1].z + b2 * control_points[2].z + b3 * control_points[3].z;
  return point;
}

geometry_msgs::Point bezierDerivative(const std::vector<geometry_msgs::Point>& control_points,
                                      double t) {
  // 三次 Bezier 一阶导，用于计算路径切向。
  const double u = 1.0 - t;
  geometry_msgs::Point point;
  point.x = 3.0 * u * u * (control_points[1].x - control_points[0].x) +
            6.0 * u * t * (control_points[2].x - control_points[1].x) +
            3.0 * t * t * (control_points[3].x - control_points[2].x);
  point.y = 3.0 * u * u * (control_points[1].y - control_points[0].y) +
            6.0 * u * t * (control_points[2].y - control_points[1].y) +
            3.0 * t * t * (control_points[3].y - control_points[2].y);
  point.z = 3.0 * u * u * (control_points[1].z - control_points[0].z) +
            6.0 * u * t * (control_points[2].z - control_points[1].z) +
            3.0 * t * t * (control_points[3].z - control_points[2].z);
  return point;
}

Eigen::Vector3d pointToEigen(const geometry_msgs::Point& point) {
  return Eigen::Vector3d(point.x, point.y, point.z);
}

Eigen::Vector3d vectorToEigen(const geometry_msgs::Vector3& vec) {
  return Eigen::Vector3d(vec.x, vec.y, vec.z);
}

geometry_msgs::Point eigenToPoint(const Eigen::Vector3d& point) {
  return makePoint(point.x(), point.y(), point.z());
}

Eigen::Quaterniond quaternionToEigen(const geometry_msgs::Quaternion& quaternion) {
  return Eigen::Quaterniond(quaternion.w, quaternion.x, quaternion.y, quaternion.z);
}

Eigen::Vector3d safeNormalize(const Eigen::Vector3d& vector,
                              const Eigen::Vector3d& fallback = Eigen::Vector3d::UnitX()) {
  // 防止 NaN/Inf 传播，并处理零长度向量归一化。
  const double norm = vector.norm();
  if (!std::isfinite(norm) || norm < 1e-6) {
    return fallback;
  }
  return vector / norm;
}
}  // namespace

// 规划器使用的本地数据结构（与消息字段一一对应）
struct SteelBarCandidate {
  // 检测消息中的钢条唯一 ID。
  int id;
  // 检测侧状态字段，当前规划逻辑暂不使用。
  std::string state;
  // center/direction 所在坐标系。
  std::string frame_id;
  // 钢条几何中心点。
  geometry_msgs::Point center;
  // 钢条轴向单位向量（在回调中归一化）。
  Eigen::Vector3d direction;
  // 检测输出保留字段。
  Eigen::Vector3d velocity;
  // 检测原始端点（当前规划未直接使用）。
  geometry_msgs::Point endpoint_lower;
  geometry_msgs::Point endpoint_upper;
  // 实际长度，用于在目标坐标系中重建上下端点。
  double length;
  // 检测累计观测次数。
  int count;
  SteelBarCandidate()
      : id(-1), direction(Eigen::Vector3d::UnitZ()), velocity(Eigen::Vector3d::Zero()), length(0.0), count(0) {}
};

struct SteelBarInfo {
  // 来自 SteelBarInfoArray 头部的坐标系和时间戳。
  std::string frame_id;
  ros::Time stamp;
  std::vector<SteelBarCandidate> bars;
};

class SteelBarPlannerNode {
 public:
  SteelBarPlannerNode()
      : nh_(),
        pnh_("~"),
        tf_buffer_(),
        tf_listener_(tf_buffer_) {
      // ------- 运行时参数 -------
      // 话题与坐标系配置。
    pnh_.param<std::string>("steel_bar_info_topic", steel_bar_info_topic_, std::string("/steel_bar_info"));
    pnh_.param<std::string>("input_cluster_topic", input_cluster_topic_, std::string("/cluster_boxes"));
    pnh_.param<std::string>("odom_topic", odom_topic_, std::string("/Odometry"));
    pnh_.param<std::string>("path_topic", path_topic_, std::string("/loop_planner_path"));
    pnh_.param<std::string>("clicked_point_topic", clicked_point_topic_, std::string("/clicked_point"));
    pnh_.param<std::string>("selected_id_topic", selected_id_topic_, std::string("/selected_cluster_id"));
      // 为空时：优先使用钢条信息坐标系规划；若其为空则退化到里程计坐标系。
    pnh_.param<std::string>("path_frame_id", path_frame_id_, std::string("camera_init"));

      // Bezier 路径采样点数量（路径离散密度）。
    pnh_.param<int>("sample_count", sample_count_, 40);
      // true：为每个候选钢条发布路径（最多 max_goal_count 条）。
      // false：只发布最近钢条路径。
    pnh_.param<bool>("publish_all_paths", publish_all_paths_, true);
      // publish_all_paths=true 时，最多考虑/发布的目标钢条数量。
    pnh_.param<int>("max_goal_count", max_goal_count_, 3);
      // TF 变换等待超时时间（秒）。
    pnh_.param<double>("tf_timeout", tf_timeout_, 0.1);
    pnh_.param<double>("click_box_tolerance", click_box_tolerance_, 0.05);
      // 是否发布调试可视化标记。
    pnh_.param<bool>("publish_debug_marker", publish_debug_marker_, false);

      // Bezier 切向长度参数：
      // 实际切向长度 = min(max, ratio * 起终点距离)，
      // 并在 buildControlPoints() 中设置 0.15m 下限以避免退化。
    pnh_.param<double>("start_tangent_length_ratio", start_tangent_length_ratio_, 0.25);
    pnh_.param<double>("start_tangent_length_max", start_tangent_length_max_, 2.0);
    pnh_.param<double>("end_tangent_length_ratio", end_tangent_length_ratio_, 0.35);
    pnh_.param<double>("end_tangent_length_max", end_tangent_length_max_, 1.5);

      // 目标端点选择策略：
      // "upper"：在规划坐标系中选取 Z 更高的端点。
      // "nearest"：选取距离当前起点更近的端点。
    pnh_.param<std::string>("goal_endpoint_mode", goal_endpoint_mode_, std::string("upper"));
    pnh_.param<double>("goal_position_bias_x", goal_position_bias_x_, 0.0);
    pnh_.param<double>("goal_position_bias_y", goal_position_bias_y_, 0.0);
    pnh_.param<double>("goal_position_bias_z", goal_position_bias_z_, 1.0);

      // 将潜在风险参数裁剪到安全范围。
    sample_count_ = std::max(2, sample_count_);
    tf_timeout_ = std::max(0.0, tf_timeout_);
    click_box_tolerance_ = std::max(0.0, click_box_tolerance_);
    start_tangent_length_ratio_ = std::max(0.0, start_tangent_length_ratio_);
    start_tangent_length_max_ = std::max(0.0, start_tangent_length_max_);
    end_tangent_length_ratio_ = std::max(0.0, end_tangent_length_ratio_);
    end_tangent_length_max_ = std::max(0.0, end_tangent_length_max_);

    path_pub_ = nh_.advertise<nav_msgs::Path>(path_topic_, 1, true);
    if (publish_debug_marker_) {
      goal_marker_pub_ = nh_.advertise<visualization_msgs::Marker>(path_topic_ + "_goal_marker", 1, true);
      path_marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>(path_topic_ + "_curve_markers", 1, true);
    }

    odom_sub_ = nh_.subscribe(odom_topic_, 10, &SteelBarPlannerNode::odomCallback, this);
    info_sub_ = nh_.subscribe(steel_bar_info_topic_, 10, &SteelBarPlannerNode::infoCallback, this);
    cluster_boxes_sub_ =
      nh_.subscribe(input_cluster_topic_, 10, &SteelBarPlannerNode::clusterBoxesCallback, this);
    clicked_point_sub_ = nh_.subscribe(clicked_point_topic_, 10, &SteelBarPlannerNode::clickedPointCallback, this);
    selected_id_pub_ = nh_.advertise<std_msgs::Int32>(selected_id_topic_, 1, true);

    ROS_INFO("[loop_planner] odom_topic=%s", odom_topic_.c_str());
    ROS_INFO("[loop_planner] steel_bar_info_topic=%s", steel_bar_info_topic_.c_str());
    ROS_INFO("[loop_planner] input_cluster_topic=%s click_box_tolerance=%.3f",
         input_cluster_topic_.c_str(), click_box_tolerance_);
    ROS_INFO("[loop_planner] path_topic=%s", path_topic_.c_str());
    ROS_INFO("[loop_planner] clicked_point_topic=%s selected_id_topic=%s",
         clicked_point_topic_.c_str(), selected_id_topic_.c_str());
    ROS_INFO("[loop_planner] publish_all_paths=%s max_goal_count=%d sample_count=%d",
             publish_all_paths_ ? "true" : "false",
             max_goal_count_,
             sample_count_);
    ROS_INFO("[loop_planner] start_tangent_length_ratio=%.3f start_tangent_length_max=%.3f end_tangent_length_ratio=%.3f end_tangent_length_max=%.3f goal_endpoint_mode=%s",
             start_tangent_length_ratio_, start_tangent_length_max_,
             end_tangent_length_ratio_, end_tangent_length_max_,
             goal_endpoint_mode_.c_str());
    ROS_INFO("[loop_planner] goal_position_bias=(%.3f, %.3f, %.3f)",
         goal_position_bias_x_, goal_position_bias_y_, goal_position_bias_z_);
  }

 private:
  void clusterBoxesCallback(const visualization_msgs::MarkerArrayConstPtr& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_cluster_boxes_.clear();
    for (const auto& marker : msg->markers) {
      if (marker.action == visualization_msgs::Marker::ADD &&
          marker.type == visualization_msgs::Marker::CUBE &&
          marker.ns == "cluster_box") {
        latest_cluster_boxes_.push_back(marker);
      }
    }
  }

  void clickedPointCallback(const geometry_msgs::PointStampedConstPtr& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (latest_cluster_boxes_.empty()) {
      ROS_WARN_THROTTLE(2.0, "[loop_planner] no recognition boxes received on %s",
                        input_cluster_topic_.c_str());
      return;
    }
    if (msg->header.frame_id.empty()) {
      ROS_WARN_THROTTLE(2.0, "[loop_planner] clicked point has empty frame_id");
      return;
    }

    geometry_msgs::PoseStamped clicked_pose;
    clicked_pose.header = msg->header;
    clicked_pose.pose.position = msg->point;
    clicked_pose.pose.orientation.w = 1.0;

    int selected_id = -1;
    double best_distance = std::numeric_limits<double>::max();
    for (const auto& box : latest_cluster_boxes_) {
      geometry_msgs::PoseStamped clicked_in_box_frame;
      if (!transformPoseToFrame(clicked_pose, box.header.frame_id, clicked_in_box_frame)) {
        continue;
      }

      Eigen::Quaterniond orientation = quaternionToEigen(box.pose.orientation);
      if (!std::isfinite(orientation.norm()) || orientation.norm() < 1e-6) {
        orientation = Eigen::Quaterniond::Identity();
      } else {
        orientation.normalize();
      }
      const Eigen::Vector3d delta =
          pointToEigen(clicked_in_box_frame.pose.position) - pointToEigen(box.pose.position);
      const Eigen::Vector3d local = orientation.conjugate() * delta;
      const Eigen::Vector3d half_size(
          0.5 * box.scale.x + click_box_tolerance_,
          0.5 * box.scale.y + click_box_tolerance_,
          0.5 * box.scale.z + click_box_tolerance_);
      if ((local.array().abs() > half_size.array()).any()) {
        continue;
      }

      const double distance = delta.norm();
      if (distance < best_distance) {
        best_distance = distance;
        selected_id = box.id;
      }
    }

    if (selected_id < 0) {
      ROS_WARN_THROTTLE(2.0, "[loop_planner] clicked point is outside all recognition boxes");
      return;
    }

    selected_bar_id_ = selected_id;
    have_selected_bar_ = true;
    std_msgs::Int32 selected_id_msg;
    selected_id_msg.data = selected_id;
    selected_id_pub_.publish(selected_id_msg);
    ROS_INFO("[loop_planner] RViz clicked point selected steel bar id=%d distance=%.3f",
             selected_id, best_distance);
    tryPublishPathLocked();
  }

  void odomCallback(const nav_msgs::OdometryConstPtr& msg) {
    // 更新最新里程计，并尝试使用最新数据立即重新规划。
    std::lock_guard<std::mutex> lock(mutex_);
    latest_odom_.header = msg->header;
    latest_odom_.pose.pose = msg->pose.pose;
    have_odom_ = true;
    tryPublishPathLocked();
  }

  void infoCallback(const pointcloud_detection::SteelBarInfoArrayConstPtr& msg) {
    // 将检测消息转换为规划器内部使用的数据结构。
    std::lock_guard<std::mutex> lock(mutex_);
    latest_info_.frame_id = msg->header.frame_id;
    latest_info_.stamp = msg->header.stamp;
    latest_info_.bars.clear();
    latest_info_.bars.reserve(msg->bars.size());
    latest_bars_.clear();
    latest_bars_.reserve(msg->bars.size());

    for (const auto& bar_msg : msg->bars) {
      SteelBarCandidate bar;
      bar.id = bar_msg.id;
      bar.state = bar_msg.state;
      bar.frame_id = msg->header.frame_id;
      bar.center = bar_msg.center;
      bar.direction = vectorToEigen(bar_msg.direction);
      bar.velocity = vectorToEigen(bar_msg.velocity);
      bar.endpoint_lower = bar_msg.endpoint_lower;
      bar.endpoint_upper = bar_msg.endpoint_upper;
      bar.length = bar_msg.length;
      bar.count = bar_msg.count;

      if (bar.direction.norm() < 1e-6) {
        bar.direction = Eigen::Vector3d::UnitZ();
      }
      bar.direction = safeNormalize(bar.direction, Eigen::Vector3d::UnitZ());
      // 将方向统一到 +Z 半空间，保证端点选择策略稳定。
      if (bar.direction.z() < 0.0) {
        bar.direction = -bar.direction;
      }

      latest_bars_.push_back(bar);
      latest_info_.bars.push_back(bar);
    }

    have_bars_ = !latest_bars_.empty();
    tryPublishPathLocked();
  }

  bool transformPoseToFrame(const geometry_msgs::PoseStamped& input,
                            const std::string& target_frame,
                            geometry_msgs::PoseStamped& output) const {
    // 快速路径：同一坐标系或坐标系信息缺失时直接返回。
    if (input.header.frame_id.empty() || target_frame.empty() || input.header.frame_id == target_frame) {
      output = input;
      output.header.frame_id = target_frame.empty() ? input.header.frame_id : target_frame;
      return true;
    }

    try {
      output = tf_buffer_.transform(input, target_frame, ros::Duration(tf_timeout_));
      return true;
    } catch (const tf2::TransformException& ex) {
      ROS_WARN_THROTTLE(2.0, "[loop_planner] TF transform failed from %s to %s: %s",
                       input.header.frame_id.c_str(), target_frame.c_str(), ex.what());
      return false;
    }
  }

  bool transformDirectionToFrame(const SteelBarCandidate& bar,
                                 const std::string& target_frame,
                                 Eigen::Vector3d& direction_out,
                                 Eigen::Vector3d& center_out) const {
    // 通过变换两个点（center 与 center+dir）来完成方向变换，
    // 再在目标坐标系中重新计算并归一化方向向量。
    geometry_msgs::PoseStamped center_pose;
    center_pose.header.frame_id = bar.frame_id;
    center_pose.pose.position = bar.center;
    center_pose.pose.orientation.w = 1.0;

    geometry_msgs::PoseStamped direction_pose = center_pose;
    direction_pose.pose.position.x += bar.direction.x();
    direction_pose.pose.position.y += bar.direction.y();
    direction_pose.pose.position.z += bar.direction.z();

    geometry_msgs::PoseStamped center_tf;
    geometry_msgs::PoseStamped direction_tf;
    if (!transformPoseToFrame(center_pose, target_frame, center_tf) ||
        !transformPoseToFrame(direction_pose, target_frame, direction_tf)) {
      return false;
    }

    center_out = pointToEigen(center_tf.pose.position);
    direction_out = safeNormalize(pointToEigen(direction_tf.pose.position) - center_out, Eigen::Vector3d::UnitZ());
    if (direction_out.z() < 0.0) {
      direction_out = -direction_out;
    }
    return true;
  }

  bool buildBarGoal(const SteelBarCandidate& bar,
                    const geometry_msgs::PoseStamped& start_pose,
                    const std::string& target_frame,
                    geometry_msgs::Point& goal_point,
                    Eigen::Vector3d& end_tangent,
                    double& bar_length) const {
    // 第一步：将钢条中心和轴向转换到规划坐标系。
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    Eigen::Vector3d direction = Eigen::Vector3d::UnitZ();
    if (!transformDirectionToFrame(bar, target_frame, direction, center)) {
      return false;
    }

    bar_length = std::max(0.0, bar.length);
    if (bar_length < 1e-6) {
      return false;
    }

    // 第二步：由中心点/轴向/长度重建两端端点。
    const Eigen::Vector3d endpoint_upper = center + 0.5 * bar_length * direction;
    const Eigen::Vector3d endpoint_lower = center - 0.5 * bar_length * direction;
    Eigen::Vector3d selected_endpoint = endpoint_upper;

    if (goal_endpoint_mode_ == "nearest") {
      // 选择与当前 UAV 位置直线距离更小的端点。
      const Eigen::Vector3d start_center = pointToEigen(start_pose.pose.position);
      const double dist_upper = (endpoint_upper - start_center).norm();
      const double dist_lower = (endpoint_lower - start_center).norm();
      selected_endpoint = (dist_upper <= dist_lower) ? endpoint_upper : endpoint_lower;
    } else {
      // 默认策略：选择规划坐标系中几何意义上的上端点。
      selected_endpoint = (endpoint_upper.z() >= endpoint_lower.z()) ? endpoint_upper : endpoint_lower;
    }

    selected_endpoint.x() += goal_position_bias_x_;
    selected_endpoint.y() += goal_position_bias_y_;
    selected_endpoint.z() += goal_position_bias_z_;

    // 钢条方向固定为 +Z，路径末端切向沿 -Z 进入钢条顶端。
    end_tangent = -direction;
    goal_point = eigenToPoint(selected_endpoint);
    return true;
  }

  std::vector<geometry_msgs::Point> buildControlPoints(const geometry_msgs::Point& start,
                                                       const geometry_msgs::Point& goal,
                                                       const Eigen::Vector3d& start_forward,
                                                       const Eigen::Vector3d& end_tangent) const {
    std::vector<geometry_msgs::Point> control_points;
    control_points.reserve(4);

    // 切向长度随路径距离自适应，但受上限约束以保证稳定性。
    const double total_distance = distance3D(start, goal);
    const double start_tangent_length = std::min(start_tangent_length_max_,
                                                 std::max(0.15, start_tangent_length_ratio_ * total_distance));
    const double end_tangent_length = std::min(end_tangent_length_max_,
                                               std::max(0.15, end_tangent_length_ratio_ * total_distance));

    const Eigen::Vector3d p0 = pointToEigen(start);
    const Eigen::Vector3d p3 = pointToEigen(goal);
    const Eigen::Vector3d p1 = p0 + start_forward * start_tangent_length;
    const Eigen::Vector3d p2 = p3 - end_tangent * end_tangent_length;

    control_points.push_back(eigenToPoint(p0));
    control_points.push_back(eigenToPoint(p1));
    control_points.push_back(eigenToPoint(p2));
    control_points.push_back(eigenToPoint(p3));
    return control_points;
  }

  nav_msgs::Path buildPath(const geometry_msgs::PoseStamped& start,
                           const geometry_msgs::PoseStamped& goal,
                           const Eigen::Vector3d& start_forward,
                           const Eigen::Vector3d& end_tangent) const {
    nav_msgs::Path path;
    path.header.frame_id = start.header.frame_id;
    path.header.stamp = ros::Time::now();

    const std::vector<geometry_msgs::Point> control_points =
        buildControlPoints(start.pose.position, goal.pose.position, start_forward, end_tangent);

    // 沿 Bezier 采样，并根据切向在 XY 平面的投影计算航向角。
    for (int i = 0; i < sample_count_; ++i) {
      const double t = (sample_count_ == 1) ? 0.0 : static_cast<double>(i) / static_cast<double>(sample_count_ - 1);
      const geometry_msgs::Point sampled = bezierPoint(control_points, t);
      const geometry_msgs::Point tangent = bezierDerivative(control_points, t);
      const double yaw = (std::fabs(tangent.x) + std::fabs(tangent.y) > 1e-9) ? std::atan2(tangent.y, tangent.x) : 0.0;

      geometry_msgs::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position = sampled;
      pose.pose.orientation = yawToQuaternion(yaw);
      path.poses.push_back(pose);
    }

    return path;
  }

  visualization_msgs::Marker makePathMarker(const nav_msgs::Path& path,
                                            int marker_id,
                                            const std::string& ns) const {
    // 生成 RViz 调试用曲线可视化标记。
    visualization_msgs::Marker marker;
    marker.header = path.header;
    marker.ns = ns;
    marker.id = marker_id;
    marker.type = visualization_msgs::Marker::LINE_STRIP;
    marker.action = visualization_msgs::Marker::ADD;
    marker.scale.x = 0.05;
    marker.color.r = 0.0f;
    marker.color.g = 0.9f;
    marker.color.b = 1.0f;
    marker.color.a = 1.0f;
    marker.lifetime = ros::Duration(0.5);
    marker.points.reserve(path.poses.size());
    for (const auto& pose : path.poses) {
      marker.points.push_back(pose.pose.position);
    }
    return marker;
  }

  void publishGoalMarker(const geometry_msgs::PoseStamped& goal) {
    if (!publish_debug_marker_) {
      return;
    }

    visualization_msgs::Marker marker;
    marker.header = goal.header;
    marker.ns = "loop_planner_goal";
    marker.id = 0;
    marker.type = visualization_msgs::Marker::SPHERE;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose = goal.pose;
    marker.scale.x = 0.25;
    marker.scale.y = 0.25;
    marker.scale.z = 0.25;
    marker.color.r = 0.1f;
    marker.color.g = 0.8f;
    marker.color.b = 1.0f;
    marker.color.a = 0.9f;
    marker.lifetime = ros::Duration(0.5);
    goal_marker_pub_.publish(marker);
  }

  std::vector<SteelBarCandidate> sortedBarsByDistance(const geometry_msgs::PoseStamped& start,
                                                      const std::string& target_frame) const {
    // 按“变换到目标坐标系后的中心点到起点距离”排序。
    std::vector<SteelBarCandidate> bars = latest_bars_;
    std::sort(bars.begin(), bars.end(), [&](const SteelBarCandidate& lhs, const SteelBarCandidate& rhs) {
      Eigen::Vector3d lhs_direction = Eigen::Vector3d::UnitZ();
      Eigen::Vector3d lhs_center = Eigen::Vector3d::Zero();
      Eigen::Vector3d rhs_direction = Eigen::Vector3d::UnitZ();
      Eigen::Vector3d rhs_center = Eigen::Vector3d::Zero();
      if (!transformDirectionToFrame(lhs, target_frame, lhs_direction, lhs_center) ||
          !transformDirectionToFrame(rhs, target_frame, rhs_direction, rhs_center)) {
        return lhs.id < rhs.id;
      }
      const double lhs_distance = (lhs_center - pointToEigen(start.pose.position)).norm();
      const double rhs_distance = (rhs_center - pointToEigen(start.pose.position)).norm();
      if (lhs_distance != rhs_distance) {
        return lhs_distance < rhs_distance;
      }
      return lhs.id < rhs.id;
    });
    return bars;
  }

  ros::Publisher& ensurePathPublisher(const std::string& topic) {
    // 按需创建每个钢条对应的发布器，避免提前创建大量无用话题。
    auto it = path_publishers_.find(topic);
    if (it != path_publishers_.end()) {
      return it->second;
    }
    auto inserted = path_publishers_.emplace(topic, nh_.advertise<nav_msgs::Path>(topic, 1, true));
    return inserted.first->second;
  }

  void tryPublishPathLocked() {
    // 主规划流程（由 odom 与 bar 回调共同触发）：
    // 1) 在目标坐标系准备起点位姿。
    // 2) 按距离选择一个或多个钢条目标。
    // 3) 为每个目标构建 Bezier 路径。
    // 4) 发布主路径 + 可选分路径 + 可选调试标记。
    if (!have_odom_ || !have_bars_) {
      return;
    }

    geometry_msgs::PoseStamped start;
    start.header = latest_odom_.header;
    start.pose = latest_odom_.pose.pose;

    std::string target_frame = path_frame_id_;
    if (target_frame.empty()) {
      target_frame = latest_info_.frame_id.empty() ? start.header.frame_id : latest_info_.frame_id;
    }
    if (target_frame.empty()) {
      ROS_WARN_THROTTLE(2.0, "[loop_planner] empty planning frame, cannot publish path");
      return;
    }

    geometry_msgs::PoseStamped start_in_frame;
    if (!transformPoseToFrame(start, target_frame, start_in_frame)) {
      return;
    }

    const Eigen::Quaterniond start_q = quaternionToEigen(start_in_frame.pose.orientation);
    Eigen::Vector3d start_forward = safeNormalize(start_q * Eigen::Vector3d::UnitX());

    std::vector<SteelBarCandidate> bars_to_publish =
        sortedBarsByDistance(start_in_frame, target_frame);
    if (have_selected_bar_) {
      const auto selected = std::find_if(
          bars_to_publish.begin(), bars_to_publish.end(),
          [&](const SteelBarCandidate& bar) { return bar.id == selected_bar_id_; });
      if (selected != bars_to_publish.end()) {
        std::rotate(bars_to_publish.begin(), selected, std::next(selected));
      }
    }

    if (publish_all_paths_) {
      // 发布最近的 N 个候选目标；已点击的识别框始终排在首位。
      if (max_goal_count_ > 0 && static_cast<int>(bars_to_publish.size()) > max_goal_count_) {
        bars_to_publish.resize(static_cast<std::size_t>(max_goal_count_));
      }
    } else {
      // 已点击时只规划该框；未点击时保留最近目标作为候选，但不发布主规划轨迹。
      if (!bars_to_publish.empty() &&
          (!have_selected_bar_ || bars_to_publish.front().id == selected_bar_id_)) {
        bars_to_publish.resize(1);
      } else {
        bars_to_publish.clear();
      }
    }

    visualization_msgs::MarkerArray curve_markers;
    bool selected_path_published = false;
    std::size_t published_count = 0;

    for (const auto& bar : bars_to_publish) {
      geometry_msgs::Point goal_point;
      Eigen::Vector3d end_tangent = Eigen::Vector3d::UnitZ();
      double bar_length = 0.0;
      if (!buildBarGoal(bar, start_in_frame, target_frame, goal_point, end_tangent, bar_length)) {
        continue;
      }

      geometry_msgs::PoseStamped goal_pose;
      goal_pose.header = start_in_frame.header;
      goal_pose.pose.position = goal_point;
      goal_pose.pose.orientation = yawToQuaternion(std::atan2(end_tangent.y(), end_tangent.x()));

      const nav_msgs::Path path = buildPath(start_in_frame, goal_pose, start_forward, end_tangent);
      if (path.poses.empty()) {
        continue;
      }

      if (have_selected_bar_ && bar.id == selected_bar_id_) {
        // 主规划话题只发布 RViz 点击选中的识别框轨迹。
        path_pub_.publish(path);
        selected_path_published = true;
      }

      if (publish_all_paths_) {
        const std::string topic = path_topic_ + "_" + std::to_string(bar.id);
        ros::Publisher& publisher = ensurePathPublisher(topic);
        publisher.publish(path);
      }

      if (publish_debug_marker_) {
        publishGoalMarker(goal_pose);
        curve_markers.markers.push_back(makePathMarker(path, bar.id, "loop_planner_path"));
      }

      ++published_count;
      ROS_INFO_THROTTLE(2.0,
                        "[loop_planner] published path for bar %d with %zu poses from (%.2f, %.2f, %.2f) to (%.2f, %.2f, %.2f), bar_length=%.2f",
                        bar.id,
                        path.poses.size(),
                        start_in_frame.pose.position.x,
                        start_in_frame.pose.position.y,
                        start_in_frame.pose.position.z,
                        goal_pose.pose.position.x,
                        goal_pose.pose.position.y,
                        goal_pose.pose.position.z,
                        bar_length);
    }

    if (publish_debug_marker_ && !curve_markers.markers.empty()) {
      path_marker_pub_.publish(curve_markers);
    }

    if (published_count == 0) {
      ROS_WARN_THROTTLE(2.0, "[loop_planner] no valid steel-bar path was published");
    }
    if (have_selected_bar_ && !selected_path_published) {
      ROS_WARN_THROTTLE(2.0,
                        "[loop_planner] selected recognition box id=%d is not available in the latest detections",
                        selected_bar_id_);
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber odom_sub_;
  ros::Subscriber info_sub_;
  ros::Subscriber cluster_boxes_sub_;
  ros::Subscriber clicked_point_sub_;
  ros::Publisher path_pub_;
  ros::Publisher selected_id_pub_;
  ros::Publisher goal_marker_pub_;
  ros::Publisher path_marker_pub_;
  std::map<std::string, ros::Publisher> path_publishers_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  std::mutex mutex_;
  nav_msgs::Odometry latest_odom_;
  SteelBarInfo latest_info_;
  std::vector<SteelBarCandidate> latest_bars_;
  std::vector<visualization_msgs::Marker> latest_cluster_boxes_;

  std::string steel_bar_info_topic_;
  std::string input_cluster_topic_;
  std::string odom_topic_;
  std::string path_topic_;
  std::string clicked_point_topic_;
  std::string selected_id_topic_;
  // 规划输出坐标系。为空时自动选择（优先 bar frame，其次 odom frame）。
  std::string path_frame_id_;
  // 每条输出路径的采样位姿数量。
  int sample_count_ = 40;
  // true：发布每个钢条对应的子话题 path_topic_ + "_id"。
  bool publish_all_paths_ = true;
  // 启用 publish_all_paths_ 时的最大候选数量。
  int max_goal_count_ = 3;
  // TF 查询超时时间（秒）。
  double tf_timeout_ = 0.1;
  double click_box_tolerance_ = 0.05;
  // 是否发布 RViz 调试标记（目标球体 + 曲线路径条）。
  bool publish_debug_marker_ = false;
  // Bezier 起点切向参数（控制点 P1 调参）。
  double start_tangent_length_ratio_ = 0.25;
  double start_tangent_length_max_ = 2.0;
  // Bezier 终点切向参数（控制点 P2 调参）。
  double end_tangent_length_ratio_ = 0.35;
  double end_tangent_length_max_ = 1.5;
  // 目标端点选择策略："upper" 或 "nearest"。
  std::string goal_endpoint_mode_ = "upper";
  // 终点位置偏置，作用于 path_frame_id 坐标系。
  double goal_position_bias_x_ = 0.0;
  double goal_position_bias_y_ = 0.0;
  double goal_position_bias_z_ = 1.0;
  // 数据就绪标志。
  bool have_odom_ = false;
  bool have_bars_ = false;
  bool have_selected_bar_ = false;
  int selected_bar_id_ = -1;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "loop_planner", ros::init_options::AnonymousName);
  SteelBarPlannerNode node;
  ros::spin();
  return 0;
}
