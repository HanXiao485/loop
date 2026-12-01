#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <std_msgs/Int32.h>
#include <std_msgs/Bool.h>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/Waypoint.h>
#include <mavros_msgs/WaypointList.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <string>
#include <vector>

namespace {

geometry_msgs::Point lerpPoint(const geometry_msgs::Point& a,
                               const geometry_msgs::Point& b,
                               double t) {
  geometry_msgs::Point p;
  p.x = a.x + (b.x - a.x) * t;
  p.y = a.y + (b.y - a.y) * t;
  p.z = a.z + (b.z - a.z) * t;
  return p;
}

double distance3D(const geometry_msgs::Point& a, const geometry_msgs::Point& b) {
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  const double dz = a.z - b.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

geometry_msgs::Quaternion yawToQuaternion(double yaw) {
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  return tf2::toMsg(q);
}

}  // namespace

class ClusterBoxWaypointPlanner {
 public:
  ClusterBoxWaypointPlanner()
      : nh_(),
        pnh_("~"),
        tf_buffer_(),
        tf_listener_(tf_buffer_) {
    pnh_.param<std::string>("selected_id_topic", selected_id_topic_, std::string("/selected_cluster_id"));
    pnh_.param<std::string>("path_topic", path_topic_, std::string("/bspline_path"));
    pnh_.param<std::string>("waypoint_topic", waypoint_topic_, std::string("/waypointslist"));
    pnh_.param<std::string>("waypoint_viz_topic", waypoint_viz_topic_, std::string("/waypointslist_viz"));
    pnh_.param<std::string>("output_frame_id", output_frame_id_, std::string(""));
    pnh_.param<int>("sample_count", sample_count_, 10);
    pnh_.param<bool>("publish_only_once_per_id", publish_only_once_per_id_, true);
    pnh_.param<double>("tf_timeout", tf_timeout_, 0.1);
    pnh_.param<bool>("require_alignment_ready", require_alignment_ready_, false);

    if (sample_count_ < 2) {
      sample_count_ = 2;
    }
    if (tf_timeout_ < 0.0) {
      tf_timeout_ = 0.0;
    }

    waypoint_pub_ = nh_.advertise<mavros_msgs::WaypointList>(waypoint_topic_, 10, true);
    waypoint_viz_pub_ = nh_.advertise<nav_msgs::Path>(waypoint_viz_topic_, 10, true);
    selected_id_sub_ = nh_.subscribe(selected_id_topic_, 10, &ClusterBoxWaypointPlanner::selectedIdCallback, this);
    ready_sub_ = nh_.subscribe("/lio_map_align/ready", 1,
                  &ClusterBoxWaypointPlanner::readyCallback, this);
    retry_timer_ = nh_.createWallTimer(ros::WallDuration(0.1),
                     &ClusterBoxWaypointPlanner::retryCallback, this);

    ROS_INFO("[cluster_box_waypoint_planner] selected_id_topic=%s", selected_id_topic_.c_str());
    ROS_INFO("[cluster_box_waypoint_planner] path_topic=%s_<id>", path_topic_.c_str());
    ROS_INFO("[cluster_box_waypoint_planner] waypoint_topic=%s", waypoint_topic_.c_str());
    ROS_INFO("[cluster_box_waypoint_planner] waypoint_viz_topic=%s", waypoint_viz_topic_.c_str());
    ROS_INFO("[cluster_box_waypoint_planner] output_frame_id=%s", output_frame_id_.empty() ? "<path frame>" : output_frame_id_.c_str());
    ROS_INFO("[cluster_box_waypoint_planner] sample_count=%d publish_only_once_per_id=%s tf_timeout=%.3f",
             sample_count_,
             publish_only_once_per_id_ ? "true" : "false",
             tf_timeout_);
    ROS_INFO("[cluster_box_waypoint_planner] private namespace: %s", pnh_.getNamespace().c_str());
  }

 private:
  void readyCallback(const std_msgs::BoolConstPtr& message) {
    if (require_alignment_ready_ && alignment_ready_ && !message->data) {
      pending_publish_ = false;
      have_selected_id_ = false;
      have_path_ = false;
    }
    alignment_ready_ = message->data;
    ready_wall_ = ros::WallTime::now();
  }

  void retryCallback(const ros::WallTimerEvent&) {
    if (require_alignment_ready_ && alignment_ready_ &&
        (ros::WallTime::now() - ready_wall_).toSec() > 1.0) {
      alignment_ready_ = false;
      pending_publish_ = false;
      have_selected_id_ = false;
      have_path_ = false;
    }
    tryPublishSelectedWaypoint();
  }

  void selectedIdCallback(const std_msgs::Int32ConstPtr& msg) {
    if (msg->data < 0) {
      ROS_WARN("[cluster_box_waypoint_planner] ignore negative selected_cluster_id=%d", msg->data);
      return;
    }

    const bool id_changed = (!have_selected_id_ || selected_id_ != msg->data);
    selected_id_ = msg->data;
    have_selected_id_ = true;
    pending_publish_ = true;

    if (id_changed) {
      subscribeToPathTopic(selected_id_);
    }
  }

  void subscribeToPathTopic(int selected_id) {
    const std::string topic = path_topic_ + "_" + std::to_string(selected_id);
    if (current_path_topic_ == topic) {
      return;
    }

    path_sub_.shutdown();
    current_path_topic_ = topic;
    have_path_ = false;
    latest_path_.poses.clear();

    path_sub_ = nh_.subscribe<nav_msgs::Path>(current_path_topic_, 10, &ClusterBoxWaypointPlanner::pathCallback, this);
    ROS_INFO("[cluster_box_waypoint_planner] subscribing to %s", current_path_topic_.c_str());
  }

  void pathCallback(const nav_msgs::PathConstPtr& msg) {
    if (!have_selected_id_) {
      return;
    }

    latest_path_ = *msg;
    have_path_ = true;
    if (!publish_only_once_per_id_) {
      pending_publish_ = true;
    }
    tryPublishSelectedWaypoint();
  }

  bool transformPose(const geometry_msgs::PoseStamped& input,
                     const std::string& target_frame,
                     geometry_msgs::PoseStamped& output) const {
    if (input.header.frame_id.empty()) {
      ROS_WARN_THROTTLE(2.0, "Rejecting path pose with empty frame_id");
      return false;
    }
    if (target_frame.empty() || input.header.frame_id == target_frame) {
      output = input;
      if (!target_frame.empty()) {
        output.header.frame_id = target_frame;
      }
      return true;
    }

    try {
      output = tf_buffer_.transform(input, target_frame, ros::Duration(tf_timeout_));
      return true;
    } catch (const tf2::TransformException& ex) {
      ROS_WARN_THROTTLE(2.0, "[cluster_box_waypoint_planner] TF transform failed from %s to %s: %s",
                        input.header.frame_id.c_str(), target_frame.c_str(), ex.what());
      return false;
    }
  }

  bool resamplePath(const nav_msgs::Path& input_path,
                    mavros_msgs::WaypointList& waypoint_list,
                    nav_msgs::Path* waypoint_path) const {
    if (require_alignment_ready_ && (input_path.header.stamp.isZero() ||
        std::abs((ros::Time::now() - input_path.header.stamp).toSec()) > 2.0)) {
      ROS_WARN_THROTTLE(2.0, "Rejecting path with stale or zero timestamp");
      return false;
    }
    if (input_path.poses.empty()) {
      ROS_WARN("[cluster_box_waypoint_planner] selected path is empty");
      return false;
    }

    const std::string target_frame = output_frame_id_.empty() ? input_path.header.frame_id : output_frame_id_;
    if (target_frame.empty()) {
      ROS_WARN("[cluster_box_waypoint_planner] path frame is empty and output_frame_id is not set");
      return false;
    }

    std::vector<geometry_msgs::PoseStamped> poses_in_frame;
    poses_in_frame.reserve(input_path.poses.size());
    for (const auto& pose : input_path.poses) {
      const auto& position = pose.pose.position;
      if (!std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(position.z)) {
        return false;
      }
      geometry_msgs::PoseStamped transformed_pose;
      if (!transformPose(pose, target_frame, transformed_pose)) {
        return false;
      }
      poses_in_frame.push_back(transformed_pose);
    }

    if (poses_in_frame.empty()) {
      ROS_WARN("[cluster_box_waypoint_planner] no valid poses left after frame transform");
      return false;
    }

    std::vector<double> cumulative_lengths;
    cumulative_lengths.reserve(poses_in_frame.size());
    cumulative_lengths.push_back(0.0);
    for (std::size_t i = 1; i < poses_in_frame.size(); ++i) {
      const double segment_length = distance3D(poses_in_frame[i - 1].pose.position, poses_in_frame[i].pose.position);
      cumulative_lengths.push_back(cumulative_lengths.back() + segment_length);
    }

    const double total_length = cumulative_lengths.back();
    const int output_count = std::max(2, sample_count_);

    waypoint_list.waypoints.clear();
    if (waypoint_path != nullptr) {
      waypoint_path->header.stamp = ros::Time::now();
      waypoint_path->header.frame_id = target_frame;
      waypoint_path->poses.clear();
    }

    auto appendSample = [&](const geometry_msgs::PoseStamped& pose, double yaw) {
      mavros_msgs::Waypoint wp;
      wp.frame = 31;
      wp.command = 10000;
      wp.is_current = waypoint_list.waypoints.empty();
      wp.autocontinue = false;
      wp.param1 = 0.0;
      wp.param2 = 1.0;
      wp.param3 = 0.0;
      wp.param4 = yaw;
      wp.x_lat = pose.pose.position.x;
      wp.y_long = pose.pose.position.y;
      wp.z_alt = pose.pose.position.z;
      waypoint_list.waypoints.push_back(wp);

      if (waypoint_path != nullptr) {
        waypoint_path->poses.push_back(pose);
      }
    };

    if (total_length < 1e-9) {
      geometry_msgs::PoseStamped pose = poses_in_frame.front();
      pose.header.frame_id = target_frame;
      pose.header.stamp = waypoint_path != nullptr ? waypoint_path->header.stamp : ros::Time::now();
      pose.pose.orientation = yawToQuaternion(0.0);
      for (int i = 0; i < output_count; ++i) {
        appendSample(pose, 0.0);
      }
      return true;
    }

    for (int i = 0; i < output_count; ++i) {
      const double ratio = (output_count == 1) ? 0.0 : static_cast<double>(i) / static_cast<double>(output_count - 1);
      const double target_s = total_length * ratio;

      auto upper_it = std::upper_bound(cumulative_lengths.begin(), cumulative_lengths.end(), target_s);
      std::size_t upper_index = static_cast<std::size_t>(std::distance(cumulative_lengths.begin(), upper_it));
      if (upper_index == 0) {
        upper_index = 1;
      }
      if (upper_index >= poses_in_frame.size()) {
        upper_index = poses_in_frame.size() - 1;
      }
      const std::size_t lower_index = upper_index - 1;

      const double lower_s = cumulative_lengths[lower_index];
      const double upper_s = cumulative_lengths[upper_index];
      const double segment_length = std::max(upper_s - lower_s, 1e-9);
      const double raw_ratio = (target_s - lower_s) / segment_length;
      const double segment_ratio = std::max(0.0, std::min(1.0, raw_ratio));

      geometry_msgs::PoseStamped pose;
      pose.header.frame_id = target_frame;
      pose.header.stamp = waypoint_path != nullptr ? waypoint_path->header.stamp : ros::Time::now();
      pose.pose.position = lerpPoint(poses_in_frame[lower_index].pose.position,
                                     poses_in_frame[upper_index].pose.position,
                                     segment_ratio);

      const double dx = poses_in_frame[upper_index].pose.position.x - poses_in_frame[lower_index].pose.position.x;
      const double dy = poses_in_frame[upper_index].pose.position.y - poses_in_frame[lower_index].pose.position.y;
      const double yaw = (std::fabs(dx) + std::fabs(dy) > 1e-9) ? std::atan2(dy, dx) : 0.0;
      pose.pose.orientation = yawToQuaternion(yaw);

      appendSample(pose, yaw);
    }

    return true;
  }

  void tryPublishSelectedWaypoint() {
    if (require_alignment_ready_ && (!alignment_ready_ || ready_wall_.isZero() ||
        (ros::WallTime::now() - ready_wall_).toSec() > 1.0)) {
      return;
    }
    if (!have_selected_id_ || !pending_publish_ || !have_path_) {
      return;
    }

    mavros_msgs::WaypointList waypoint_list;
    nav_msgs::Path waypoint_path;
    if (!resamplePath(latest_path_, waypoint_list, &waypoint_path)) {
      return;
    }

    waypoint_pub_.publish(waypoint_list);
    waypoint_viz_pub_.publish(waypoint_path);

    const auto& first_waypoint = waypoint_list.waypoints.front();
    ROS_INFO("[cluster_box_waypoint_planner] published sampled path for cluster id %d: points=%zu frame=%s",
             selected_id_,
             waypoint_list.waypoints.size(),
             waypoint_path.header.frame_id.c_str());
    ROS_INFO("[cluster_box_waypoint_planner] first waypoint: x=%.3f y=%.3f z=%.3f yaw=%.3f",
             first_waypoint.x_lat,
             first_waypoint.y_long,
             first_waypoint.z_alt,
             first_waypoint.param4);

    pending_publish_ = false;
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber selected_id_sub_;
  ros::Subscriber path_sub_;
  ros::Subscriber ready_sub_;
  ros::WallTimer retry_timer_;
  ros::WallTime ready_wall_;
  bool alignment_ready_ = false;
  bool require_alignment_ready_ = false;
  ros::Publisher waypoint_pub_;
  ros::Publisher waypoint_viz_pub_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  std::string selected_id_topic_;
  std::string path_topic_;
  std::string current_path_topic_;
  std::string waypoint_topic_;
  std::string waypoint_viz_topic_;
  std::string output_frame_id_;
  int sample_count_ = 10;
  bool publish_only_once_per_id_ = true;
  double tf_timeout_ = 0.1;

  int selected_id_ = -1;
  bool have_selected_id_ = false;
  bool have_path_ = false;
  bool pending_publish_ = false;
  nav_msgs::Path latest_path_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "waypointslist_publisher");
  ClusterBoxWaypointPlanner node;
  ros::spin();
  return 0;
}
