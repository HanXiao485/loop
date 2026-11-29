#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/String.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/passthrough.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>

#include <geometry_msgs/TransformStamped.h>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <vector>

struct Detection {  // 单帧聚类后的检测结果，包含中心点、包围盒和点数。
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  Eigen::Vector3d min_corner = Eigen::Vector3d::Zero();
  Eigen::Vector3d max_corner = Eigen::Vector3d::Zero();
  Eigen::Vector3d size = Eigen::Vector3d::Zero();
  int count = 0;
};

struct Track {  // 单个目标轨迹，使用卡尔曼滤波维护位置和速度。
  enum class MotionState {
    TENTATIVE,
    STATIC_LOCKED,
    MOVING,
  };

  int id = 0;
  MotionState motion_state = MotionState::TENTATIVE;
  Eigen::Matrix<double, 6, 1> state = Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 6> covariance = Eigen::Matrix<double, 6, 6>::Identity();
  Eigen::Vector3d size_ema = Eigen::Vector3d::Zero();
  Eigen::Vector3d locked_center = Eigen::Vector3d::Zero();
  Eigen::Vector3d locked_size = Eigen::Vector3d::Zero();
  int point_count = 0;
  int consecutive_hits = 0;
  int consecutive_misses = 0;
  int static_frames = 0;
  int moving_frames = 0;

  void initialize(int new_id, const Detection& detection) {  // 新目标初始化为待确认状态，等待连续命中后再确认输出。
    id = new_id;
    motion_state = MotionState::TENTATIVE;
    state.setZero();
    state.head<3>() = detection.center;
    covariance.setIdentity();
    covariance.topLeftCorner<3, 3>() *= 1.0;
    covariance.bottomRightCorner<3, 3>() *= 10.0;
    size_ema = detection.size;
    locked_center = detection.center;
    locked_size = detection.size;
    point_count = detection.count;
    consecutive_hits = 1;
    consecutive_misses = 0;
    static_frames = 0;
    moving_frames = 0;
  }

  void predict(double dt, double process_noise) {  // 使用常速度模型预测下一时刻的位置。
    if (dt <= 0.0) {
      return;
    }

    Eigen::Matrix<double, 6, 6> transition = Eigen::Matrix<double, 6, 6>::Identity();
    transition(0, 3) = dt;
    transition(1, 4) = dt;
    transition(2, 5) = dt;

    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;
    const double dt4 = dt2 * dt2;

    Eigen::Matrix<double, 6, 6> process = Eigen::Matrix<double, 6, 6>::Zero();
    for (int axis = 0; axis < 3; ++axis) {
      process(axis, axis) = dt4 * 0.25 * process_noise;
      process(axis, axis + 3) = dt3 * 0.5 * process_noise;
      process(axis + 3, axis) = dt3 * 0.5 * process_noise;
      process(axis + 3, axis + 3) = dt2 * process_noise;
    }

    state = transition * state;
    covariance = transition * covariance * transition.transpose() + process;
  }

  void update(const Detection& detection, double measurement_noise, double size_alpha) {  // 用当前检测更新轨迹状态，并对尺寸做平滑。
    Eigen::Matrix<double, 3, 6> observation = Eigen::Matrix<double, 3, 6>::Zero();
    observation(0, 0) = 1.0;
    observation(1, 1) = 1.0;
    observation(2, 2) = 1.0;

    Eigen::Matrix3d measurement_covariance = Eigen::Matrix3d::Identity() * measurement_noise;
    const Eigen::Vector3d innovation = detection.center - observation * state;
    const Eigen::Matrix3d s = observation * covariance * observation.transpose() + measurement_covariance;
    const Eigen::Matrix<double, 6, 3> kalman_gain = covariance * observation.transpose() * s.inverse();

    state += kalman_gain * innovation;
    covariance = (Eigen::Matrix<double, 6, 6>::Identity() - kalman_gain * observation) * covariance;

    if (size_ema.isZero(0)) {
      size_ema = detection.size;
    } else {
      size_ema = size_alpha * detection.size + (1.0 - size_alpha) * size_ema;
    }
    point_count = detection.count;
  }

  Eigen::Vector3d predictedCenter() const {
    return state.head<3>();
  }

  Eigen::Vector3d velocity() const {
    return state.tail<3>();
  }

  double speed() const {
    return velocity().norm();
  }

  Eigen::Vector3d outputCenter() const {
    if (motion_state == MotionState::STATIC_LOCKED) {
      return locked_center;
    }
    return predictedCenter();
  }

  Eigen::Vector3d outputSize() const {
    if (motion_state == MotionState::STATIC_LOCKED) {
      return locked_size;
    }
    return size_ema;
  }

  std::string stateName() const {
    switch (motion_state) {
      case MotionState::TENTATIVE:
        return "tentative";
      case MotionState::STATIC_LOCKED:
        return "static";
      case MotionState::MOVING:
        return "moving";
    }
    return "unknown";
  }
};

struct ArchivedTrack {  // 离线目标缓存，用于目标重新出现时复用之前的 id。
  int id = 0;
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  Eigen::Vector3d size = Eigen::Vector3d::Zero();
  int point_count = 0;
  ros::Time last_seen_stamp;
};

class ClusterBoxNode {
 public:
  ClusterBoxNode() : nh_(), pnh_("~"), tf_listener_(tf_buffer_) {  // 读取基础分割、聚类和跟踪参数。
    pnh_.param<std::string>("input_topic", input_topic_, std::string("/cloud_registered_segmented"));  // 订阅的输入点云话题，默认接收上游分割后的彩色点云。
    pnh_.param<std::string>("marker_topic", marker_topic_, std::string("/cluster_boxes"));  // 发布检测框和文本标记的话题，方便在 RViz 中显示。
    pnh_.param<std::string>("info_topic", info_topic_, std::string("/cluster_info"));  // 发布结构化字符串信息的话题，便于外部程序消费。
    pnh_.param<double>("height_min", height_min_, -3.0);  // 聚类前的高度下限，单位米，用于剔除明显不在目标带内的点。
    pnh_.param<double>("height_max", height_max_, -2.0);  // 聚类前的高度上限，单位米，用于限制只处理目标可能出现的高度区间。
    pnh_.param<double>("cluster_tolerance", cluster_tolerance_, 0.5);  // 欧式聚类的空间距离阈值，控制目标分裂与合并的敏感度。
    pnh_.param<int>("min_cluster_size", min_cluster_size_, 20);  // 形成有效目标所需的最小点数，避免噪声点误生成检测框。
    pnh_.param<int>("max_cluster_size", max_cluster_size_, 100000);  // 单个聚类允许的最大点数，过大通常意味着多个目标连成一团。
    pnh_.param<double>("box_padding", box_padding_, 0.2);  // 包围盒外扩的安全边距，避免框过于紧贴点云边缘。
    pnh_.param<int>("ground_color_r", ground_color_r_, 0);  // 需要忽略的地面颜色红色分量，匹配上游分割的颜色编码。
    pnh_.param<int>("ground_color_g", ground_color_g_, 255);  // 需要忽略的地面颜色绿色分量。
    pnh_.param<int>("ground_color_b", ground_color_b_, 0);  // 需要忽略的地面颜色蓝色分量。
    pnh_.param<int>("ground_color_tol", ground_color_tol_, 10);  // 地面颜色匹配容差，避免颜色编码有轻微偏差时漏过滤。
    pnh_.param<int>("queue_size", queue_size_, 1);  // 订阅队列长度，实时处理场景通常保持较小值以降低延迟。

    pnh_.param<double>("track_association_distance", track_association_distance_, 1.0);  // 轨迹与当前检测框匹配的最大中心距离，单位米。
    pnh_.param<int>("confirm_hits", confirm_hits_, 4);  // 新轨迹进入正式状态前需要连续命中的次数，用于过滤低频目标。
    pnh_.param<int>("max_missed_frames", max_missed_frames_, 2);  // 轨迹在丢失后保留的最大帧数，超过后直接删除。
    pnh_.param<double>("static_velocity_threshold", static_velocity_threshold_, 0.06);  // 判定静止的速度阈值，低于该值时更倾向于锁定位置。
    pnh_.param<double>("moving_velocity_threshold", moving_velocity_threshold_, 0.15);  // 判定运动的速度阈值，高于该值时进入持续更新模式。
    pnh_.param<int>("static_confirm_frames", static_confirm_frames_, 3);  // 从运动切回静止锁定前，需要连续低速的帧数。
    pnh_.param<int>("motion_confirm_frames", motion_confirm_frames_, 2);  // 从静止切换为运动跟踪前，需要连续高速的帧数。
    pnh_.param<double>("process_noise", process_noise_, 0.8);  // 卡尔曼滤波过程噪声，越大表示越允许目标状态突然变化。
    pnh_.param<double>("measurement_noise", measurement_noise_, 0.08);  // 卡尔曼滤波测量噪声，越大表示越不信任单帧检测结果。
    pnh_.param<double>("size_smoothing_alpha", size_smoothing_alpha_, 0.25);  // 尺寸平滑系数，越小框尺寸越稳定，越大越跟随当前检测。
    pnh_.param<double>("min_box_size", min_box_size_, 0.05);  // 检测框最小边长，防止静止锁定或噪声估计导致盒子塌缩。
    pnh_.param<double>("reid_match_distance", reid_match_distance_, 1.0);  // 重新识别时允许恢复同一 id 的最大中心距离，单位米。
    pnh_.param<double>("reid_max_age_sec", reid_max_age_sec_, 20.0);  // 离线缓存目标的最长保留时间，单位秒。
    pnh_.param<std::string>("tracking_frame", tracking_frame_, std::string("camera_init"));  // 轨迹统一使用的固定坐标系，当前默认与 FAST_LIO / vision_to_mavros 的世界参考帧一致。
    pnh_.param<double>("min_box_extent", min_box_extent_, 0.10);  // 聚类后包围盒单轴允许的最小尺寸，单位米，用于滤除过小噪声聚类。
    pnh_.param<double>("max_box_extent", max_box_extent_, 6.00);  // 聚类后包围盒单轴允许的最大尺寸，单位米，用于滤除过大粘连聚类。

    marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>(marker_topic_, 1);
    info_pub_ = nh_.advertise<std_msgs::String>(info_topic_, 1);

    sub_ = nh_.subscribe(input_topic_, queue_size_, &ClusterBoxNode::cloudCb, this);

    ROS_INFO("[pointcloud_segmentation] cluster box node listening to %s", input_topic_.c_str());
  }

 private:
  struct MatchCandidate {
    double distance = 0.0;
    int track_id = 0;
    std::size_t detection_index = 0;
  };

  struct ReidCandidate {  // 离线轨迹与当前检测框之间的重识别候选关系。
    double distance = 0.0;
    int archived_track_id = 0;
    std::size_t detection_index = 0;
  };

  bool transformCloudToTrackingFrame(const sensor_msgs::PointCloud2ConstPtr& msg, sensor_msgs::PointCloud2& transformed_msg) {  // 将输入点云转换到固定跟踪坐标系，保证目标离线后重识别仍在同一参考系内完成。
    if (tracking_frame_.empty() || msg->header.frame_id == tracking_frame_) {
      transformed_msg = *msg;
      return true;
    }

    try {
      const geometry_msgs::TransformStamped transform = tf_buffer_.lookupTransform(
          tracking_frame_, msg->header.frame_id, msg->header.stamp, ros::Duration(0.2));
      tf2::doTransform(*msg, transformed_msg, transform);
      transformed_msg.header.frame_id = tracking_frame_;
      return true;
    } catch (const tf2::TransformException& ex) {
      ROS_WARN_THROTTLE(1.0, "[pointcloud_segmentation] 无法把点云从 %s 转换到 %s：%s",
                        msg->header.frame_id.c_str(), tracking_frame_.c_str(), ex.what());
      return false;
    }
  }

  std::vector<Detection> extractDetections(const pcl::PointCloud<pcl::PointXYZRGB>::Ptr& cloud_z_filtered) const {  // 先做欧式聚类，再把每个聚类转换成一个检测框，供后续轨迹匹配使用。
    std::vector<Detection> detections;

    if (cloud_z_filtered->empty()) {
      return detections;
    }

    pcl::search::KdTree<pcl::PointXYZRGB>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZRGB>);
    tree->setInputCloud(cloud_z_filtered);

    std::vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<pcl::PointXYZRGB> ec;
    ec.setClusterTolerance(cluster_tolerance_);
    ec.setMinClusterSize(min_cluster_size_);
    ec.setMaxClusterSize(max_cluster_size_);
    ec.setSearchMethod(tree);
    ec.setInputCloud(cloud_z_filtered);
    ec.extract(cluster_indices);

    for (const auto& indices : cluster_indices) {
      Detection detection;
      detection.min_corner = Eigen::Vector3d::Constant(std::numeric_limits<double>::max());
      detection.max_corner = Eigen::Vector3d::Constant(-std::numeric_limits<double>::max());

      for (int index : indices.indices) {
        const auto& point = cloud_z_filtered->points[index];
        detection.min_corner.x() = std::min(detection.min_corner.x(), static_cast<double>(point.x));
        detection.min_corner.y() = std::min(detection.min_corner.y(), static_cast<double>(point.y));
        detection.min_corner.z() = std::min(detection.min_corner.z(), static_cast<double>(point.z));
        detection.max_corner.x() = std::max(detection.max_corner.x(), static_cast<double>(point.x));
        detection.max_corner.y() = std::max(detection.max_corner.y(), static_cast<double>(point.y));
        detection.max_corner.z() = std::max(detection.max_corner.z(), static_cast<double>(point.z));
      }

      detection.min_corner.array() -= box_padding_;
      detection.max_corner.array() += box_padding_;
      detection.size = detection.max_corner - detection.min_corner;

      if (detection.size.x() < min_box_extent_ || detection.size.y() < min_box_extent_ || detection.size.z() < min_box_extent_) {
        continue;
      }
      if (detection.size.x() > max_box_extent_ || detection.size.y() > max_box_extent_ || detection.size.z() > max_box_extent_) {
        continue;
      }

      detection.center = 0.5 * (detection.min_corner + detection.max_corner);
      detection.count = static_cast<int>(indices.indices.size());
      detections.push_back(detection);
    }

    return detections;
  }

  std::vector<int> updateTracks(const std::vector<Detection>& detections, double dt, const ros::Time& stamp) {  // 先预测轨迹状态，再做最近邻匹配，最后更新轨迹的静止/运动状态。
    std::vector<int> removed_track_ids;

    for (auto& kv : tracks_) {
      kv.second.predict(dt, process_noise_);
    }

    std::map<int, bool> track_matched;
    for (const auto& kv : tracks_) {
      track_matched[kv.first] = false;
    }

    std::vector<bool> detection_matched(detections.size(), false);
    std::vector<MatchCandidate> candidates;
    candidates.reserve(tracks_.size() * detections.size());

    for (const auto& kv : tracks_) {
      const Track& track = kv.second;
      const Eigen::Vector3d track_center = track.predictedCenter();
      for (std::size_t i = 0; i < detections.size(); ++i) {
        const double distance = (track_center - detections[i].center).norm();
        if (distance <= track_association_distance_) {
          candidates.push_back(MatchCandidate{distance, track.id, i});
        }
      }
    }

    std::sort(candidates.begin(), candidates.end(), [](const MatchCandidate& lhs, const MatchCandidate& rhs) {
      if (lhs.distance != rhs.distance) {
        return lhs.distance < rhs.distance;
      }
      if (lhs.track_id != rhs.track_id) {
        return lhs.track_id < rhs.track_id;
      }
      return lhs.detection_index < rhs.detection_index;
    });

    for (const auto& candidate : candidates) {
      if (track_matched[candidate.track_id] || detection_matched[candidate.detection_index]) {
        continue;
      }

      auto track_it = tracks_.find(candidate.track_id);
      if (track_it == tracks_.end()) {
        continue;
      }

      Track& track = track_it->second;
      const Detection& detection = detections[candidate.detection_index];

      track.update(detection, measurement_noise_, size_smoothing_alpha_);
      track.consecutive_misses = 0;
      track.consecutive_hits = std::min(track.consecutive_hits + 1, confirm_hits_ + 1);

      const double speed = track.speed();
      if (speed <= static_velocity_threshold_) {
        track.static_frames += 1;
        track.moving_frames = 0;
      } else if (speed >= moving_velocity_threshold_) {
        track.moving_frames += 1;
        track.static_frames = 0;
      } else {
        track.static_frames = 0;
        track.moving_frames = 0;
      }

      if (track.motion_state == Track::MotionState::TENTATIVE) {
        if (track.consecutive_hits >= confirm_hits_) {
          if (track.moving_frames >= motion_confirm_frames_ || speed >= moving_velocity_threshold_) {
            track.motion_state = Track::MotionState::MOVING;
          } else {
            track.motion_state = Track::MotionState::STATIC_LOCKED;
            track.locked_center = track.predictedCenter();
            track.locked_size = track.size_ema.cwiseMax(Eigen::Vector3d::Constant(min_box_size_));
          }
        }
      } else if (track.motion_state == Track::MotionState::STATIC_LOCKED) {
        if (track.moving_frames >= motion_confirm_frames_) {
          track.motion_state = Track::MotionState::MOVING;
        }
      } else if (track.motion_state == Track::MotionState::MOVING) {
        if (track.static_frames >= static_confirm_frames_) {
          track.motion_state = Track::MotionState::STATIC_LOCKED;
          track.locked_center = track.predictedCenter();
          track.locked_size = track.size_ema.cwiseMax(Eigen::Vector3d::Constant(min_box_size_));
        }
      }

      if (track.motion_state == Track::MotionState::STATIC_LOCKED) {
        track.locked_size = track.locked_size.cwiseMax(Eigen::Vector3d::Constant(min_box_size_));
      }

      track_matched[candidate.track_id] = true;
      detection_matched[candidate.detection_index] = true;
    }

    for (const auto& kv : tracks_) {
      if (track_matched[kv.first]) {
        continue;
      }

      Track& track = tracks_[kv.first];
      track.consecutive_hits = 0;
      track.consecutive_misses += 1;
      track.static_frames = 0;
      track.moving_frames = 0;

      if (track.motion_state == Track::MotionState::TENTATIVE || track.consecutive_misses > max_missed_frames_) {
        archiveTrack(track);  // 进入离线缓存，供后续目标重新出现时复用原 id。
        removed_track_ids.push_back(track.id);
      }
    }

    for (int track_id : removed_track_ids) {
      tracks_.erase(track_id);
    }

    std::vector<ReidCandidate> reid_candidates;
    reid_candidates.reserve(inactive_tracks_.size() * detections.size());
    for (const auto& archived_track : inactive_tracks_) {
      if (!isArchivedTrackValid(archived_track, stamp)) {
        continue;
      }
      for (std::size_t i = 0; i < detections.size(); ++i) {
        const double distance = (archived_track.center - detections[i].center).norm();
        if (distance <= reid_match_distance_) {
          reid_candidates.push_back(ReidCandidate{distance, archived_track.id, i});
        }
      }
    }

    std::sort(reid_candidates.begin(), reid_candidates.end(), [](const ReidCandidate& lhs, const ReidCandidate& rhs) {
      if (lhs.distance != rhs.distance) {
        return lhs.distance < rhs.distance;
      }
      if (lhs.archived_track_id != rhs.archived_track_id) {
        return lhs.archived_track_id < rhs.archived_track_id;
      }
      return lhs.detection_index < rhs.detection_index;
    });

    std::map<int, bool> archived_track_matched;
    for (const auto& archived_track : inactive_tracks_) {
      archived_track_matched[archived_track.id] = false;
    }

    for (const auto& candidate : reid_candidates) {
      if (archived_track_matched[candidate.archived_track_id] || detection_matched[candidate.detection_index]) {
        continue;
      }

      auto archived_it = std::find_if(inactive_tracks_.begin(), inactive_tracks_.end(), [&](const ArchivedTrack& archived_track) {
        return archived_track.id == candidate.archived_track_id;
      });
      if (archived_it == inactive_tracks_.end()) {
        continue;
      }

      if (!isArchivedTrackValid(*archived_it, stamp)) {
        continue;
      }

      Track track;
      track.initialize(archived_it->id, detections[candidate.detection_index]);
      track.motion_state = Track::MotionState::MOVING;
      track.consecutive_hits = confirm_hits_;
      track.consecutive_misses = 0;
      track.static_frames = 0;
      track.moving_frames = 1;
      tracks_.emplace(track.id, track);

      archived_track_matched[candidate.archived_track_id] = true;
      detection_matched[candidate.detection_index] = true;

      inactive_tracks_.erase(archived_it);
    }

    purgeArchivedTracks(stamp);  // 清理过期的离线目标缓存，避免历史 id 无限增长。

    for (std::size_t i = 0; i < detections.size(); ++i) {
      if (detection_matched[i]) {
        continue;
      }

      Track track;
      track.initialize(next_track_id_++, detections[i]);
      tracks_.emplace(track.id, track);
    }

    return removed_track_ids;
  }

  void archiveTrack(const Track& track) {  // 将刚消失的轨迹写入离线缓存，保留位置、尺寸和时间戳。
    ArchivedTrack archived_track;
    archived_track.id = track.id;
    archived_track.center = track.outputCenter();
    archived_track.size = track.outputSize().cwiseMax(Eigen::Vector3d::Constant(min_box_size_));
    archived_track.point_count = track.point_count;
    archived_track.last_seen_stamp = last_frame_stamp_;

    inactive_tracks_.erase(
        std::remove_if(inactive_tracks_.begin(), inactive_tracks_.end(), [&](const ArchivedTrack& item) {
          return item.id == archived_track.id;
        }),
        inactive_tracks_.end());
    inactive_tracks_.push_back(archived_track);
  }

  bool isArchivedTrackValid(const ArchivedTrack& archived_track, const ros::Time& now) const {  // 判断离线缓存是否仍然有效。
    if (archived_track.last_seen_stamp.isZero()) {
      return true;
    }
    const double age = (now - archived_track.last_seen_stamp).toSec();
    return age >= 0.0 && age <= reid_max_age_sec_;
  }

  void purgeArchivedTracks(const ros::Time& now) {  // 删除超过保留时间的离线缓存轨迹。
    inactive_tracks_.erase(
        std::remove_if(inactive_tracks_.begin(), inactive_tracks_.end(), [&](const ArchivedTrack& archived_track) {
          return !isArchivedTrackValid(archived_track, now);
        }),
        inactive_tracks_.end());
  }

  void publishTracks(const sensor_msgs::PointCloud2& msg, const std::vector<int>& removed_track_ids) {  // 只发布已确认的轨迹，静止目标保持锁定位置，运动目标持续更新位置。
    visualization_msgs::MarkerArray markers;
    std::ostringstream info_ss;
    info_ss << "[";

    bool first = true;
    for (const auto& kv : tracks_) {
      const Track& track = kv.second;
      if (track.motion_state == Track::MotionState::TENTATIVE) {
        continue;
      }

      const Eigen::Vector3d center = track.outputCenter();
      Eigen::Vector3d size = track.outputSize();
      size = size.cwiseMax(Eigen::Vector3d::Constant(min_box_size_));

      const Eigen::Vector3d min_corner = center - 0.5 * size;
      const Eigen::Vector3d max_corner = center + 0.5 * size;

      visualization_msgs::Marker cube;
      cube.header = msg.header;
      cube.ns = "cluster_box";
      // cube.id = track.id * 2;
      cube.id = track.id;
      cube.type = visualization_msgs::Marker::CUBE;
      cube.action = visualization_msgs::Marker::ADD;
      cube.pose.position.x = center.x();
      cube.pose.position.y = center.y();
      cube.pose.position.z = center.z();
      cube.pose.orientation.w = 1.0;
      cube.scale.x = size.x();
      cube.scale.y = size.y();
      cube.scale.z = size.z();
      cube.color = paletteColor(track.id);
      cube.color.a = 0.3f;
      cube.lifetime = ros::Duration(0.6);
      markers.markers.push_back(cube);

      visualization_msgs::Marker text;
      text.header = msg.header;
      text.ns = "cluster_text";
      // text.id = track.id * 2 + 1;
      text.id = track.id;
      text.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
      text.action = visualization_msgs::Marker::ADD;
      text.pose.position.x = center.x();
      text.pose.position.y = center.y();
      text.pose.position.z = max_corner.z() + 0.05;
      text.pose.orientation.w = 1.0;
      text.scale.z = 0.15;
      text.color = paletteColor(track.id);
      text.color.a = 1.0f;
      text.text = std::to_string(track.id) + ":" + track.stateName();
      text.lifetime = ros::Duration(0.6);
      markers.markers.push_back(text);

      if (!first) {
        info_ss << ",";
      }
      first = false;
      info_ss << "{\"id\":" << track.id
              << ",\"state\":\"" << track.stateName() << "\""
              << ",\"center\":[" << center.x() << "," << center.y() << "," << center.z() << "]"
              << ",\"min\":[" << min_corner.x() << "," << min_corner.y() << "," << min_corner.z() << "]"
              << ",\"max\":[" << max_corner.x() << "," << max_corner.y() << "," << max_corner.z() << "]"
              << ",\"count\":" << track.point_count
              << "}";
    }

    for (int removed_track_id : removed_track_ids) {
      visualization_msgs::Marker cube_delete;
      cube_delete.header = msg.header;
      cube_delete.ns = "cluster_box";
      cube_delete.id = removed_track_id * 2;
      cube_delete.action = visualization_msgs::Marker::DELETE;
      markers.markers.push_back(cube_delete);

      visualization_msgs::Marker text_delete;
      text_delete.header = msg.header;
      text_delete.ns = "cluster_text";
      text_delete.id = removed_track_id * 2 + 1;
      text_delete.action = visualization_msgs::Marker::DELETE;
      markers.markers.push_back(text_delete);
    }

    info_ss << "]";

    marker_pub_.publish(markers);
    std_msgs::String info_msg;
    info_msg.data = info_ss.str();
    info_pub_.publish(info_msg);
  }

  void cloudCb(const sensor_msgs::PointCloud2ConstPtr& msg) {  // 点云回调入口，负责过滤、聚类、轨迹更新和结果发布。
    sensor_msgs::PointCloud2 tracking_frame_msg;
    if (!transformCloudToTrackingFrame(msg, tracking_frame_msg)) {
      return;
    }

    pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>());
    pcl::fromROSMsg(tracking_frame_msg, *cloud);

    pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_z_filtered(new pcl::PointCloud<pcl::PointXYZRGB>());
    for (const auto& point : cloud->points) {
      const bool is_ground_color = (std::abs(static_cast<int>(point.r) - ground_color_r_) <= ground_color_tol_) &&
                                   (std::abs(static_cast<int>(point.g) - ground_color_g_) <= ground_color_tol_) &&
                                   (std::abs(static_cast<int>(point.b) - ground_color_b_) <= ground_color_tol_);
      if (is_ground_color) {
        continue;
      }
      if (point.z >= height_min_ && point.z <= height_max_) {
        cloud_z_filtered->points.push_back(point);
      }
    }

    cloud_z_filtered->width = static_cast<uint32_t>(cloud_z_filtered->points.size());
    cloud_z_filtered->height = 1;
    cloud_z_filtered->is_dense = true;

    const ros::Time stamp = tracking_frame_msg.header.stamp.isZero() ? ros::Time::now() : tracking_frame_msg.header.stamp;
    double dt = 0.1;
    if (!last_frame_stamp_.isZero()) {
      dt = (stamp - last_frame_stamp_).toSec();
      if (dt <= 0.0 || !std::isfinite(dt)) {
        dt = 0.1;
      }
      dt = std::min(std::max(dt, 0.01), 1.0);
    }
    last_frame_stamp_ = stamp;

    const std::vector<Detection> detections = extractDetections(cloud_z_filtered);
    const std::vector<int> removed_track_ids = updateTracks(detections, dt, stamp);
    publishTracks(tracking_frame_msg, removed_track_ids);
  }

  std_msgs::ColorRGBA paletteColor(int id) const {  // 为不同轨迹分配固定且可区分的颜色，便于 RViz 中观察轨迹稳定性。
    static const std::vector<std::array<float, 3>> colors = {
        {1.0f, 0.0f, 0.0f},
        {0.0f, 1.0f, 0.0f},
        {0.0f, 0.0f, 1.0f},
        {1.0f, 1.0f, 0.0f},
        {1.0f, 0.0f, 1.0f},
        {0.0f, 1.0f, 1.0f}};

    const std::array<float, 3>& color = colors[static_cast<std::size_t>(id) % colors.size()];
    std_msgs::ColorRGBA output;
    output.r = color[0];
    output.g = color[1];
    output.b = color[2];
    output.a = 1.0f;
    return output;
  }

  ros::NodeHandle nh_, pnh_;
  ros::Subscriber sub_;
  ros::Publisher marker_pub_;
  ros::Publisher info_pub_;

  std::string input_topic_;
  std::string marker_topic_;
  std::string info_topic_;
  double height_min_;
  double height_max_;
  double cluster_tolerance_;
  double box_padding_;
  double track_association_distance_;
  double static_velocity_threshold_;
  double moving_velocity_threshold_;
  double process_noise_;
  double measurement_noise_;
  double size_smoothing_alpha_;
  double min_box_size_;
  double reid_match_distance_;
  double reid_max_age_sec_;
  std::string tracking_frame_;
  double min_box_extent_;
  double max_box_extent_;
  int min_cluster_size_;
  int max_cluster_size_;
  int queue_size_;
  int ground_color_r_;
  int ground_color_g_;
  int ground_color_b_;
  int ground_color_tol_;
  int confirm_hits_;
  int max_missed_frames_;
  int static_confirm_frames_;
  int motion_confirm_frames_;
  int next_track_id_ = 1;

  std::map<int, Track> tracks_;
  std::vector<ArchivedTrack> inactive_tracks_;
  ros::Time last_frame_stamp_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "pointcloud_detection");
  ClusterBoxNode node;
  ros::spin();
  return 0;
}
