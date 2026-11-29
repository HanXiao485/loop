#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/Quaternion.h>
#include <visualization_msgs/MarkerArray.h>
#include <visualization_msgs/Marker.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <map>
#include <string>
#include <vector>

namespace {

// 小型工具函数放在匿名命名空间内，以便它们只在本翻译单元内可见，避免污染包级符号空间。

geometry_msgs::Point makePoint(double x, double y, double z) {
  geometry_msgs::Point p;
  p.x = x;
  p.y = y;
  p.z = z;
  return p;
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
  const double u = 1.0 - t;
  const double b0 = u * u * u;
  const double b1 = 3.0 * u * u * t;
  const double b2 = 3.0 * u * t * t;
  const double b3 = t * t * t;

  geometry_msgs::Point p;
  p.x = b0 * control_points[0].x + b1 * control_points[1].x + b2 * control_points[2].x + b3 * control_points[3].x;
  p.y = b0 * control_points[0].y + b1 * control_points[1].y + b2 * control_points[2].y + b3 * control_points[3].y;
  p.z = b0 * control_points[0].z + b1 * control_points[1].z + b2 * control_points[2].z + b3 * control_points[3].z;
  return p;
}

bool isCubeMarker(const visualization_msgs::Marker& marker) {
  return marker.type == visualization_msgs::Marker::CUBE &&
         marker.action != visualization_msgs::Marker::DELETE &&
         marker.action != visualization_msgs::Marker::DELETEALL;
}

// 检测到的目标与原始标记 id 一起存储。
// id 用于创建稳定的每个目标的输出话题和调试标记。
struct GoalCandidate {
  int marker_id = -1;
  geometry_msgs::PoseStamped pose;
};

}  // namespace

class BoxBsplinePlannerNode {
 public:
  BoxBsplinePlannerNode()
      : nh_(),
        pnh_("~"),
        tf_buffer_(),
        tf_listener_(tf_buffer_) {
    // 参数统一从 launch 导入的 `config/params.yaml` 中读取。
    pnh_.param<std::string>("input_cluster_topic", input_cluster_topic_, std::string("/cluster_boxes"));
    pnh_.param<std::string>("odom_topic", odom_topic_, std::string("/Odometry"));
    pnh_.param<std::string>("path_topic", path_topic_, std::string("/bspline_path"));
    pnh_.param<std::string>("path_frame_id", path_frame_id_, std::string(""));
    pnh_.param<int>("sample_count", sample_count_, 40);
    pnh_.param<double>("lateral_offset_ratio", lateral_offset_ratio_, 1.0);
    pnh_.param<double>("max_lateral_offset", max_lateral_offset_, 0.5);
    pnh_.param<double>("goal_z_offset", goal_z_offset_, 1.0);
    pnh_.param<bool>("publish_all_paths", publish_all_paths_, true);
    pnh_.param<int>("max_goal_count", max_goal_count_, 3);
    pnh_.param<double>("tf_timeout", tf_timeout_, 0.1);
    pnh_.param<bool>("publish_debug_marker", publish_debug_marker_, false);

    ROS_INFO("[loop_planner] private namespace: %s", pnh_.getNamespace().c_str());

    sample_count_ = std::max(2, sample_count_);
    if (lateral_offset_ratio_ < 0.0) {
      lateral_offset_ratio_ = 0.0;
    }
    if (max_lateral_offset_ < 0.0) {
      max_lateral_offset_ = 0.0;
    }
    if (max_goal_count_ < 1) {
      max_goal_count_ = 1;
    }
    if (tf_timeout_ < 0.0) {
      tf_timeout_ = 0.0;
    }

    path_pub_ = nh_.advertise<nav_msgs::Path>(path_topic_, 1, true);
    if (publish_debug_marker_) {
      debug_marker_pub_ = nh_.advertise<visualization_msgs::Marker>(path_topic_ + "_goal_marker", 1, true);
      path_marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>(path_topic_ + "_curve_markers", 1, true);
    }

    odom_sub_ = nh_.subscribe(odom_topic_, 10, &BoxBsplinePlannerNode::odomCallback, this);
    box_sub_ = nh_.subscribe(input_cluster_topic_, 10, &BoxBsplinePlannerNode::boxCallback, this);

    ROS_INFO("[loop_planner] odom_topic=%s", odom_topic_.c_str());
    ROS_INFO("[loop_planner] input_cluster_topic=%s", input_cluster_topic_.c_str());
    ROS_INFO("[loop_planner] path_topic=%s", path_topic_.c_str());
    ROS_INFO("[loop_planner] publish_all_paths=%s max_goal_count=%d lateral_offset_ratio=%.2f max_lateral_offset=%.2f goal_z_offset=%.3f",
         publish_all_paths_ ? "true" : "false",
         max_goal_count_,
         lateral_offset_ratio_,
         max_lateral_offset_,
         goal_z_offset_);
  }

 private:
  void odomCallback(const nav_msgs::OdometryConstPtr& msg) {
    // 里程计表示规划问题的起始状态。只保留最新位姿，节点不做历史轨迹拟合。
    std::lock_guard<std::mutex> lock(mutex_);
    latest_odom_.header = msg->header;
    latest_odom_.pose.pose = msg->pose.pose;
    have_odom_ = true;
    tryPublishPathLocked();
  }

  void boxCallback(const visualization_msgs::MarkerArrayConstPtr& msg) {
    std::vector<GoalCandidate> candidates;
    candidates.reserve(msg->markers.size());

    // 聚类节点会同时发布 cube 标记和文本标记。
    // 仅保留 cube 标记，表示实际的空间目标中心。
    for (const auto& marker : msg->markers) {
      if (!isCubeMarker(marker)) {
        continue;
      }

      geometry_msgs::PoseStamped goal;
      goal.header = marker.header;
      goal.pose = marker.pose;
      candidates.push_back(GoalCandidate{marker.id, goal});
    }

    std::lock_guard<std::mutex> lock(mutex_);
    latest_goal_candidates_.swap(candidates);
    have_goal_candidates_ = !latest_goal_candidates_.empty();
    tryPublishPathLocked();
  }

  bool transformPoseToFrame(const geometry_msgs::PoseStamped& input,
                            const std::string& target_frame,
                            geometry_msgs::PoseStamped& output) const {
    // 系统将感知和里程计发布在不同的坐标系中。
    // 该辅助函数在计算距离或生成轨迹前，将位姿规范化到规划坐标系。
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

  bool selectNearestGoal(const geometry_msgs::PoseStamped& start,
                         const std::string& target_frame,
                         const std::vector<GoalCandidate>& candidates,
                         GoalCandidate& selected_goal) const {
    // 当多目标发布被禁用时，仍需保证行为确定性。此处选择三维空间中
    // 与起点最近的聚类中心作为唯一的规划目标。
    if (candidates.empty()) {
      return false;
    }

    if (target_frame.empty()) {
      return false;
    }

    double best_distance = std::numeric_limits<double>::max();
    bool found = false;
    GoalCandidate best_goal;

    for (const auto& candidate : candidates) {
      geometry_msgs::PoseStamped transformed_goal;
      if (!transformPoseToFrame(candidate.pose, target_frame, transformed_goal)) {
        continue;
      }

      const double d = distance3D(start.pose.position, transformed_goal.pose.position);
      if (d < best_distance) {
        best_distance = d;
        best_goal = candidate;
        best_goal.pose = transformed_goal;
        found = true;
      }
    }

    if (!found) {
      return false;
    }

    selected_goal = best_goal;
    return true;
  }

  std::vector<geometry_msgs::Point> buildControlPoints(const geometry_msgs::Point& start,
                                                       const geometry_msgs::Point& goal) const {
    // 一个用 4 个控制点的闭合三次 B 样条等价于三次 Bezier 曲线。
    // 我们有意将两个内侧控制点朝相反方向弯曲，使生成的路径呈明显曲线而非近似直线。
    // 如需更强的弯曲，请增大 `lateral_offset_ratio_`。
    std::vector<geometry_msgs::Point> control_points;
    control_points.reserve(4);

    const geometry_msgs::Point p1_base = lerpPoint(start, goal, 0.25);
    const geometry_msgs::Point p2_base = lerpPoint(start, goal, 0.75);

    geometry_msgs::Point p1 = p1_base;
    geometry_msgs::Point p2 = p2_base;

    const double dx = goal.x - start.x;
    const double dy = goal.y - start.y;
    const double horizontal_norm = std::sqrt(dx * dx + dy * dy);
    if (horizontal_norm > 1e-6 && lateral_offset_ratio_ > 0.0) {
      // 将内侧控制点朝相反方向弯曲，使路径先偏离起点与目标之间的连线，然后再回到该连线。
      // 这是在不引入障碍感知优化器的情况下保证路径可见弯曲的最简单方法。
      const double bend = std::min(max_lateral_offset_, lateral_offset_ratio_ * horizontal_norm + 0.1);
      const double perp_x = -dy / horizontal_norm;
      const double perp_y = dx / horizontal_norm;
      p1.x += perp_x * bend;
      p1.y += perp_y * bend;
      p2.x -= perp_x * bend;
      p2.y -= perp_y * bend;
    }

    control_points.push_back(start);
    control_points.push_back(p1);
    control_points.push_back(p2);
    control_points.push_back(goal);
    return control_points;
  }

  nav_msgs::Path buildPath(const geometry_msgs::PoseStamped& start,
                           const geometry_msgs::PoseStamped& goal) const {
    // 对三次曲线进行采样，生成可执行的路径。
    // 每个采样点转换为一个 PoseStamped，便于下游控制器直接使用或在 RViz 中显示。
    nav_msgs::Path path;
    path.header.frame_id = start.header.frame_id;
    path.header.stamp = ros::Time::now();

    const std::vector<geometry_msgs::Point> control_points =
        buildControlPoints(start.pose.position, goal.pose.position);

    geometry_msgs::Quaternion last_orientation = yawToQuaternion(0.0);
    for (int i = 0; i < sample_count_; ++i) {
      const double t = (sample_count_ == 1) ? 0.0 : static_cast<double>(i) / static_cast<double>(sample_count_ - 1);
      const geometry_msgs::Point sampled = bezierPoint(control_points, t);
      const double dt = 1e-3;
      const double t_next = std::min(1.0, t + dt);
      const geometry_msgs::Point sampled_next = bezierPoint(control_points, t_next);
      const double vx = sampled_next.x - sampled.x;
      const double vy = sampled_next.y - sampled.y;
      const double yaw = (std::fabs(vx) + std::fabs(vy) > 1e-9) ? std::atan2(vy, vx) : 0.0;
      last_orientation = yawToQuaternion(yaw);

      geometry_msgs::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position = sampled;
      pose.pose.orientation = last_orientation;
      path.poses.push_back(pose);
    }

    return path;
  }

  visualization_msgs::Marker makePathMarker(const nav_msgs::Path& path,
                                            int marker_id,
                                            const std::string& ns) const {
    // 可选的调试可视化（供 RViz 使用）。将采样得到的曲线发布为线条，便于快速检查形状和连续性。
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

  void publishDebugGoalMarker(const geometry_msgs::PoseStamped& goal) {
    if (!publish_debug_marker_) {
      return;
    }

    // A small sphere marker makes the chosen goal center visible in RViz.
    visualization_msgs::Marker marker;
    marker.header = goal.header;
    marker.ns = "loop_planner";
    marker.id = 0;
    marker.type = visualization_msgs::Marker::SPHERE;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose = goal.pose;
    marker.scale.x = 0.3;
    marker.scale.y = 0.3;
    marker.scale.z = 0.3;
    marker.color.r = 0.1f;
    marker.color.g = 0.8f;
    marker.color.b = 1.0f;
    marker.color.a = 0.9f;
    marker.lifetime = ros::Duration(0.5);
    debug_marker_pub_.publish(marker);
  }

  void tryPublishPathLocked() {
    // 所有状态更新由 `mutex_` 串行化处理。这样可以确保在回调异步到达时
    // 最新的里程计和聚类候选保持一致性。
    if (!have_odom_ || !have_goal_candidates_) {
      return;
    }

    geometry_msgs::PoseStamped start;
    start.header = latest_odom_.header;
    start.pose = latest_odom_.pose.pose;

    const std::string target_frame = path_frame_id_.empty() ? start.header.frame_id : path_frame_id_;
    if (target_frame.empty()) {
      ROS_WARN_THROTTLE(2.0, "[loop_planner] empty planning frame, cannot publish path");
      return;
    }

    geometry_msgs::PoseStamped start_in_frame;
    if (!transformPoseToFrame(start, target_frame, start_in_frame)) {
      return;
    }

    std::vector<GoalCandidate> goals_to_publish;
    if (publish_all_paths_) {
      // Multi-target mode: publish a path for each detected box center.
      goals_to_publish = latest_goal_candidates_;
      if (static_cast<int>(goals_to_publish.size()) > max_goal_count_) {
        goals_to_publish.resize(static_cast<std::size_t>(max_goal_count_));
      }
    } else {
      // Single-target fallback: keep the closest box only.
      GoalCandidate selected_goal;
      if (!selectNearestGoal(start_in_frame, target_frame, latest_goal_candidates_, selected_goal)) {
        return;
      }
      goals_to_publish.push_back(selected_goal);
    }

    visualization_msgs::MarkerArray curve_markers;
    std::size_t published_count = 0;
    for (const auto& goal_candidate : goals_to_publish) {
      geometry_msgs::PoseStamped goal_in_frame;
      if (!transformPoseToFrame(goal_candidate.pose, target_frame, goal_in_frame)) {
        continue;
      }

      // 在检测到的框中心 z 值基础上应用配置的垂直偏移。
      goal_in_frame.pose.position.z += goal_z_offset_;

      // 为每个目标单独生成一条轨迹，话题名直接追加识别 id 作为后缀，方便下游按目标精确订阅。
      const nav_msgs::Path path = buildPath(start_in_frame, goal_in_frame);
      if (path.poses.empty()) {
        continue;
      }

      const std::string topic = path_topic_ + "_" + std::to_string(goal_candidate.marker_id);
      ros::Publisher& publisher = ensurePathPublisher(topic);
      publisher.publish(path);

      if (publish_debug_marker_) {
        publishDebugGoalMarker(goal_in_frame);
        curve_markers.markers.push_back(makePathMarker(path, goal_candidate.marker_id, "loop_planner_path"));
      }

      last_goal_ = goal_in_frame;
      have_last_goal_ = true;
      ++published_count;

      ROS_INFO_THROTTLE(2.0,
                        "[loop_planner] published path on %s with %zu poses from (%.2f, %.2f, %.2f) to (%.2f, %.2f, %.2f)",
                        topic.c_str(),
                        path.poses.size(),
                        start_in_frame.pose.position.x,
                        start_in_frame.pose.position.y,
                        start_in_frame.pose.position.z,
                        goal_in_frame.pose.position.x,
                        goal_in_frame.pose.position.y,
                        goal_in_frame.pose.position.z);
    }

    if (publish_debug_marker_ && !curve_markers.markers.empty()) {
      path_marker_pub_.publish(curve_markers);
    }

    if (published_count == 0) {
      ROS_WARN_THROTTLE(2.0, "[loop_planner] no valid goal paths were published");
    }
  }

  ros::Publisher& ensurePathPublisher(const std::string& topic) {
    // 每个目标对应一个独立的锁存轨迹话题，按需创建可以避免一次性生成过多发布器。
    auto it = path_publishers_.find(topic);
    if (it != path_publishers_.end()) {
      return it->second;
    }

    auto inserted = path_publishers_.emplace(topic, nh_.advertise<nav_msgs::Path>(topic, 1, true));
    return inserted.first->second;
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber odom_sub_;
  ros::Subscriber box_sub_;
  ros::Publisher path_pub_;
  ros::Publisher debug_marker_pub_;
  ros::Publisher path_marker_pub_;
  std::map<std::string, ros::Publisher> path_publishers_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  std::mutex mutex_;
  // Latest inputs from perception and odometry.
  nav_msgs::Odometry latest_odom_;
  std::vector<GoalCandidate> latest_goal_candidates_;
  geometry_msgs::PoseStamped last_goal_;

  std::string input_cluster_topic_;
  std::string odom_topic_;
  std::string path_topic_;
  std::string path_frame_id_;
  int sample_count_ = 40;
  double lateral_offset_ratio_ = 0.0;
  double max_lateral_offset_ = 0.5;
  double goal_z_offset_ = 0.0;
  bool publish_all_paths_ = true;
  int max_goal_count_ = 8;
  double tf_timeout_ = 0.1;
  bool publish_debug_marker_ = false;
  bool have_odom_ = false;
  bool have_goal_candidates_ = false;
  bool have_last_goal_ = false;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "loop_planner_base");
  BoxBsplinePlannerNode node;
  ros::spin();
  return 0;
}
