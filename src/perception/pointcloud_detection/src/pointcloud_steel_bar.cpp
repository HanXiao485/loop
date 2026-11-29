#include <ros/ros.h>
// 本文件实现一个基于上游分割结果的“细长钢条（杆状物）”提取节点。
// 核心流程：订阅分割点云 -> 欧式聚类 -> 每个聚类做 PCA（协方差矩阵特征分解）
// 得到主轴方向与三个主尺度 -> 根据主轴长度/次轴尺度比（拉长比）和横截面尺寸阈值
// 判断该聚类是否为细长钢条候选 -> 发布候选点云、RViz 立方体与文字标注、以及结构化信息。
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/ColorRGBA.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include <pointcloud_detection/SteelBarInfo.h>
#include <pointcloud_detection/SteelBarInfoArray.h>

#include <pcl/common/common.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <deque>
#include <map>
#include <sstream>
#include <string>
#include <vector>


namespace {

struct BarFeature {
  Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  Eigen::Vector3d size = Eigen::Vector3d::Zero();
  Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
  int point_count = 0;
  double elongation_ratio = 0.0;
};

struct Color {
  float r;
  float g;
  float b;
};

struct BarDetection {
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  Eigen::Vector3d size = Eigen::Vector3d::Zero();
  Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
  int count = 0;
};

struct Track {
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
  Eigen::Matrix3d rotation_ema = Eigen::Matrix3d::Identity();
  Eigen::Vector3d locked_center = Eigen::Vector3d::Zero();
  Eigen::Vector3d locked_size = Eigen::Vector3d::Zero();
  Eigen::Matrix3d locked_rotation = Eigen::Matrix3d::Identity();
  int point_count = 0;
  int consecutive_hits = 0;
  int consecutive_misses = 0;
  int static_frames = 0;
  int moving_frames = 0;

  void initialize(int new_id, const BarDetection& detection) {
    id = new_id;
    motion_state = MotionState::TENTATIVE;
    state.setZero();
    state.head<3>() = detection.center;
    covariance.setIdentity();
    covariance.topLeftCorner<3, 3>() *= 1.0;
    covariance.bottomRightCorner<3, 3>() *= 10.0;
    size_ema = detection.size;
    rotation_ema = detection.rotation;
    locked_center = detection.center;
    locked_size = detection.size;
    locked_rotation = detection.rotation;
    point_count = detection.count;
    consecutive_hits = 1;
    consecutive_misses = 0;
    static_frames = 0;
    moving_frames = 0;
  }

  void predict(double dt, double process_noise) {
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

  void update(const BarDetection& detection, double measurement_noise, double size_alpha) {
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
    rotation_ema = detection.rotation;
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

  Eigen::Matrix3d outputRotation() const {
    if (motion_state == MotionState::STATIC_LOCKED) {
      return locked_rotation;
    }
    return rotation_ema;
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

// `BarFeature`：每个聚类（候选钢条）的特征描述
// - centroid: 聚类点集的几何重心（未考虑 PCA 方向偏移）
// - center: 按主轴方向修正后的包围盒中心（用于 RViz 可视化）
// - size: 包围盒在主轴坐标系下的三个轴向尺寸（长度、次轴、次轴）
// - rotation: 将点云从世界坐标系到主轴坐标系的旋转矩阵（列向量为主轴基向量）
// - point_count: 聚类包含的点数
// - elongation_ratio: 主轴长度 / 最大次轴尺寸（用于判定是否细长）

// `Color`：简易 RGB 颜色容器，取值范围 [0,1]

double clamp01(double value) {
  return std::max(0.0, std::min(1.0, value));
}

Color colorForIndex(int index) {
  static const std::array<Color, 6> colors = {{
      {1.0f, 0.3f, 0.3f},
      {0.3f, 1.0f, 0.3f},
      {0.3f, 0.6f, 1.0f},
      {1.0f, 0.8f, 0.3f},
      {1.0f, 0.3f, 1.0f},
      {0.3f, 1.0f, 1.0f}}};
  return colors[static_cast<std::size_t>(index) % colors.size()];
}

std_msgs::ColorRGBA toColorMsg(const Color& color) {
  std_msgs::ColorRGBA msg;
  msg.r = color.r;
  msg.g = color.g;
  msg.b = color.b;
  msg.a = 1.0f;
  return msg;
}

template <typename PointT>
void pushColoredPoint(const PointT& source_point,
                      const std_msgs::ColorRGBA& color,
                      pcl::PointCloud<pcl::PointXYZRGB>& colored_cloud) {
  pcl::PointXYZRGB point;
  point.x = source_point.x;
  point.y = source_point.y;
  point.z = source_point.z;
  point.r = static_cast<std::uint8_t>(std::round(clamp01(color.r) * 255.0));
  point.g = static_cast<std::uint8_t>(std::round(clamp01(color.g) * 255.0));
  point.b = static_cast<std::uint8_t>(std::round(clamp01(color.b) * 255.0));
  colored_cloud.push_back(point);
}

// pushColoredPoint: 将任意点类型（含 x,y,z）拷贝到带颜色的 `pcl::PointXYZRGB` 中，
// 并将 Color 转换为 0-255 的 uint8 值。这里使用 `clamp01` 避免颜色溢出。


}  // namespace

class SteelBarSegmentNode {
 public:
  SteelBarSegmentNode() : nh_(), pnh_("~") {
    pnh_.param<std::string>("input_topic", input_topic_, std::string("/cloud_registered_segmented"));
    pnh_.param<std::string>("output_topic", output_topic_, std::string("/steel_bar_cloud"));
    pnh_.param<std::string>("marker_topic", marker_topic_, std::string("/steel_bar_markers"));
    pnh_.param<std::string>("info_topic", info_topic_, std::string("/steel_bar_info"));
    pnh_.param<int>("queue_size", queue_size_, 1);
    pnh_.param<int>("accumulation_frame_count", accumulation_frame_count_, 5);
    pnh_.param<bool>("publish_before_buffer_full", publish_before_buffer_full_, true);

    pnh_.param<double>("cluster_tolerance", cluster_tolerance_, 0.25);
    pnh_.param<bool>("enable_adaptive_clustering", enable_adaptive_clustering_, true);
    pnh_.param<double>("adaptive_cluster_tolerance_scale", adaptive_cluster_tolerance_scale_, 2.5);
    pnh_.param<double>("adaptive_cluster_tolerance_max", adaptive_cluster_tolerance_max_, 0.35);
    pnh_.param<int>("min_cluster_size", min_cluster_size_, 2);
    pnh_.param<int>("max_cluster_size", max_cluster_size_, 100000);

    pnh_.param<double>("min_length", min_length_, 0.30);
    pnh_.param<double>("max_cross_section_extent", max_cross_section_extent_, 0.20);
    pnh_.param<double>("min_elongation_ratio", min_elongation_ratio_, 3.0);
    pnh_.param<double>("box_padding", box_padding_, 0.05);

    pnh_.param<double>("track_association_distance", track_association_distance_, 0.50);
    pnh_.param<int>("confirm_hits", confirm_hits_, 3);
    pnh_.param<int>("max_missed_frames", max_missed_frames_, 2);
    pnh_.param<double>("static_velocity_threshold", static_velocity_threshold_, 0.03);
    pnh_.param<double>("moving_velocity_threshold", moving_velocity_threshold_, 0.10);
    pnh_.param<int>("static_confirm_frames", static_confirm_frames_, 3);
    pnh_.param<int>("motion_confirm_frames", motion_confirm_frames_, 2);
    pnh_.param<double>("process_noise", process_noise_, 0.4);
    pnh_.param<double>("measurement_noise", measurement_noise_, 0.05);
    pnh_.param<double>("size_smoothing_alpha", size_smoothing_alpha_, 0.20);
    pnh_.param<double>("min_box_size", min_box_size_, 0.04);

    output_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(output_topic_, 1, false);
    marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>(marker_topic_, 1, false);
    info_pub_ = nh_.advertise<pointcloud_detection::SteelBarInfoArray>(info_topic_, 1, false);

    sub_ = nh_.subscribe(input_topic_, queue_size_, &SteelBarSegmentNode::cloudCb, this);

    ROS_INFO("[pointcloud_steel_bar] input: %s", input_topic_.c_str());
    ROS_INFO("[pointcloud_steel_bar] output: %s", output_topic_.c_str());
    ROS_INFO("[pointcloud_steel_bar] accumulation_frame_count=%d publish_before_buffer_full=%d",
         accumulation_frame_count_, publish_before_buffer_full_ ? 1 : 0);
    ROS_INFO("[pointcloud_steel_bar] cluster_tolerance=%.3f adaptive=%d scale=%.3f max=%.3f min_cluster_size=%d max_cluster_size=%d",
         cluster_tolerance_, enable_adaptive_clustering_ ? 1 : 0,
         adaptive_cluster_tolerance_scale_, adaptive_cluster_tolerance_max_,
         min_cluster_size_, max_cluster_size_);
    ROS_INFO("[pointcloud_steel_bar] min_length=%.3f max_cross_section_extent=%.3f min_elongation_ratio=%.3f",
             min_length_, max_cross_section_extent_, min_elongation_ratio_);
    ROS_INFO("[pointcloud_steel_bar] track_association_distance=%.3f confirm_hits=%d max_missed_frames=%d static_vel=%.3f moving_vel=%.3f",
         track_association_distance_, confirm_hits_, max_missed_frames_, static_velocity_threshold_, moving_velocity_threshold_);
  }

 private:
  struct MatchCandidate {
    double distance = 0.0;
    int track_id = 0;
    std::size_t detection_index = 0;
  };

  // 说明：节点的主要参数（可通过 ROS param 在 launch 中配置）：
  // - input_topic/output_topic/marker_topic/info_topic: 话题名配置
  // - accumulation_frame_count: 滑动窗口累积的帧数，值越大越能抑制单帧扫描噪声，但延迟也越大
  // - publish_before_buffer_full: 缓冲未满时是否仍然输出结果；开启后可降低启动阶段等待时间
  // - cluster_tolerance/min_cluster_size/max_cluster_size: 欧式聚类参数，控制聚类尺度与噪声过滤
  // - enable_adaptive_clustering/adaptive_cluster_tolerance_scale/adaptive_cluster_tolerance_max:
  //   根据当前帧点云稀疏程度自适应放大聚类半径，适合“点少但目标彼此分离较远”的场景
  // - min_length/max_cross_section_extent/min_elongation_ratio: 钢条判定阈值
  // - track_association_distance/confirm_hits/max_missed_frames: 轨迹关联与保活参数
  // - static_velocity_threshold/moving_velocity_threshold/static_confirm_frames/motion_confirm_frames:
  //   用于把目标分成静止锁定与运动更新两类，以抑制静止目标抖动
  // - process_noise/measurement_noise/size_smoothing_alpha/min_box_size: 卡尔曼滤波与尺寸平滑参数
  // - box_padding: 可视化包围盒外扩，避免框贴点云边界

  pcl::PointCloud<pcl::PointXYZRGB>::Ptr mergeAccumulatedCloud() const {
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr merged(new pcl::PointCloud<pcl::PointXYZRGB>());
    for (const auto& frame_cloud : accumulation_buffer_) {
      if (frame_cloud == nullptr || frame_cloud->empty()) {
        continue;
      }
      *merged += *frame_cloud;
    }
    merged->width = static_cast<uint32_t>(merged->size());
    merged->height = 1;
    merged->is_dense = false;
    return merged;
  }

  double estimateClusterTolerance(const pcl::PointCloud<pcl::PointXYZRGB>::ConstPtr& cloud) const {
    if (!enable_adaptive_clustering_ || cloud == nullptr || cloud->size() < 2) {
      return cluster_tolerance_;
    }

    pcl::search::KdTree<pcl::PointXYZRGB> tree;
    tree.setInputCloud(cloud);

    std::vector<double> nearest_distances;
    nearest_distances.reserve(cloud->size());
    std::vector<int> indices(2);
    std::vector<float> squared_distances(2);
    for (std::size_t i = 0; i < cloud->size(); ++i) {
      if (tree.nearestKSearch(static_cast<int>(i), 2, indices, squared_distances) < 2) {
        continue;
      }
      const double distance = std::sqrt(static_cast<double>(squared_distances[1]));
      if (std::isfinite(distance) && distance > 0.0) {
        nearest_distances.push_back(distance);
      }
    }

    if (nearest_distances.empty()) {
      return cluster_tolerance_;
    }

    const std::size_t mid = nearest_distances.size() / 2;
    std::nth_element(nearest_distances.begin(), nearest_distances.begin() + static_cast<std::ptrdiff_t>(mid), nearest_distances.end());
    double adaptive_tolerance = nearest_distances[mid] * adaptive_cluster_tolerance_scale_;
    if (adaptive_cluster_tolerance_max_ > 0.0) {
      adaptive_tolerance = std::min(adaptive_tolerance, adaptive_cluster_tolerance_max_);
    }
    return std::max(cluster_tolerance_, adaptive_tolerance);
  }

  bool computeBarFeature(const pcl::PointCloud<pcl::PointXYZRGB>::ConstPtr& cloud,
                         const pcl::PointIndices& indices,
                         BarFeature& feature) const {
    // 1) 基本有效性检查：空聚类直接返回
    if (indices.indices.empty()) {
      return false;
    }

    // 2) 计算聚类点的几何重心（centroid）：用于协方差计算的均值中心
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    int valid_point_count = 0;
    for (int index : indices.indices) {
      const auto& point = cloud->points[static_cast<std::size_t>(index)];
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
        continue;
      }
      centroid.x() += static_cast<double>(point.x);
      centroid.y() += static_cast<double>(point.y);
      centroid.z() += static_cast<double>(point.z);
      ++valid_point_count;
    }

    // 少于 2 个有效点无法构建协方差矩阵与主方向
    // 至少要有两个点才能形成线段型目标；如果只有单点则无法判断主方向
    if (valid_point_count < 2) {
      return false;
    }

    centroid /= static_cast<double>(valid_point_count);

    // 3) 计算点集协方差矩阵：Cov = 1/N sum (x-mean)(x-mean)^T
    //    协方差矩阵的特征分解给出主方向（特征向量）和沿这些方向的方差（特征值）
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (int index : indices.indices) {
      const auto& point = cloud->points[static_cast<std::size_t>(index)];
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
        continue;
      }
      const Eigen::Vector3d diff(static_cast<double>(point.x) - centroid.x(),
                                 static_cast<double>(point.y) - centroid.y(),
                                 static_cast<double>(point.z) - centroid.z());
      covariance += diff * diff.transpose();
    }
    covariance /= static_cast<double>(valid_point_count);

    // 4) 对协方差矩阵做特征分解，得到按升序排列的特征值/特征向量
    //    eigenvectors.col(0) 对应最小特征值，col(2) 对应最大特征值
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
    if (solver.info() != Eigen::Success) {
      return false;
    }

    const Eigen::Matrix3d eigenvectors = solver.eigenvectors();
    // 我们希望列 0 是主轴（最大方差方向），因此把特征向量按从大到小重排
    std::array<int, 3> order = {2, 1, 0};
    Eigen::Matrix3d rotation = Eigen::Matrix3d::Zero();
    for (int i = 0; i < 3; ++i) {
      rotation.col(i) = eigenvectors.col(order[static_cast<std::size_t>(i)]);
    }
    // 保证旋转矩阵为右手坐标系（行列式为正）
    if (rotation.determinant() < 0.0) {
      rotation.col(2) *= -1.0;
    }

    // 5) 将点投影到主轴坐标系（rotation.transpose()），计算每个轴上的最小/最大投影值
    //    这样可以得到聚类在主轴坐标系下的有界盒尺寸（size = max - min）
    Eigen::Vector3d min_projection = Eigen::Vector3d::Constant(std::numeric_limits<double>::max());
    Eigen::Vector3d max_projection = Eigen::Vector3d::Constant(-std::numeric_limits<double>::max());
    for (int index : indices.indices) {
      const auto& point = cloud->points[static_cast<std::size_t>(index)];
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
        continue;
      }
      const Eigen::Vector3d diff(static_cast<double>(point.x) - centroid.x(),
                                 static_cast<double>(point.y) - centroid.y(),
                                 static_cast<double>(point.z) - centroid.z());
      const Eigen::Vector3d projection = rotation.transpose() * diff;
      min_projection = min_projection.cwiseMin(projection);
      max_projection = max_projection.cwiseMax(projection);
    }

    // 6) 计算尺寸与拉长比并应用判定阈值
    const Eigen::Vector3d size = max_projection - min_projection;
    if (size.x() <= 0.0 || size.y() <= 0.0 || size.z() <= 0.0) {
      return false;
    }

    // 主轴为 size.x()（因为我们将最大的特征向量放在第 0 列），次轴为 y/z
    const double secondary_extent = std::max(size.y(), size.z());
    const double elongation = size.x() / std::max(secondary_extent, 1e-6);
    // 判定条件：主轴长度需超过 `min_length_`，横截面尺寸不能超过 `max_cross_section_extent_`，
    // 并且主轴/次轴比（elongation）要大于 `min_elongation_ratio_`，满足则为细长钢条
    if (size.x() < min_length_ || secondary_extent > max_cross_section_extent_ || elongation < min_elongation_ratio_) {
      return false;
    }

    feature.centroid = centroid;
    feature.center = centroid + rotation * (0.5 * (max_projection + min_projection));
    feature.size = size;
    feature.rotation = rotation;
    feature.point_count = valid_point_count;
    feature.elongation_ratio = elongation;
    return true;
  }

  bool featureToDetection(const BarFeature& feature, BarDetection& detection) const {
    detection.center = feature.center;
    detection.size = feature.size;
    detection.rotation = feature.rotation;
    detection.count = feature.point_count;
    return true;
  }

  std::vector<int> updateTracks(const std::vector<BarDetection>& detections, double dt) {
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
      const BarDetection& detection = detections[candidate.detection_index];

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
            track.locked_rotation = track.rotation_ema;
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
          track.locked_rotation = track.rotation_ema;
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
        removed_track_ids.push_back(track.id);
      }
    }

    for (int track_id : removed_track_ids) {
      tracks_.erase(track_id);
    }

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

  void publishTracks(const std_msgs::Header& header, const std::vector<int>& removed_track_ids) {
    visualization_msgs::MarkerArray markers;
    pointcloud_detection::SteelBarInfoArray info_msg;
    info_msg.header = header;

    for (const auto& kv : tracks_) {
      const Track& track = kv.second;
      if (track.motion_state == Track::MotionState::TENTATIVE) {
        continue;
      }

      const Eigen::Vector3d center = track.outputCenter();
      Eigen::Vector3d size = track.outputSize();
      size = size.cwiseMax(Eigen::Vector3d::Constant(min_box_size_));
      const Eigen::Matrix3d rotation = track.outputRotation();

      visualization_msgs::Marker cube;
      cube.header = header;
      cube.ns = "steel_bar_box";
      cube.id = track.id;
      cube.type = visualization_msgs::Marker::CUBE;
      cube.action = visualization_msgs::Marker::ADD;
      cube.pose.position.x = center.x();
      cube.pose.position.y = center.y();
      cube.pose.position.z = center.z();
      const Eigen::Quaterniond q(rotation);
      cube.pose.orientation.x = q.x();
      cube.pose.orientation.y = q.y();
      cube.pose.orientation.z = q.z();
      cube.pose.orientation.w = q.w();
      cube.scale.x = size.x();
      cube.scale.y = size.y();
      cube.scale.z = size.z();
      cube.color = toColorMsg(colorForIndex(track.id));
      cube.color.a = 0.3f;
      cube.lifetime = ros::Duration(0.6);
      markers.markers.push_back(cube);

      visualization_msgs::Marker text;
      text.header = header;
      text.ns = "steel_bar_text";
      text.id = track.id;
      text.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
      text.action = visualization_msgs::Marker::ADD;
      text.pose.position.x = center.x();
      text.pose.position.y = center.y();
      text.pose.position.z = center.z() + 0.5 * size.z() + 0.10;
      text.pose.orientation.w = 1.0;
      text.scale.z = 0.15;
      text.color = toColorMsg(colorForIndex(track.id));
      text.color.a = 1.0f;
      text.text = std::to_string(track.id) + ":" + track.stateName();
      text.lifetime = ros::Duration(0.6);
      markers.markers.push_back(text);

      Eigen::Vector3d direction = rotation.col(0).normalized();
      if (direction.z() < 0.0) {
        direction = -direction;
      }
      const double length = size.x();
      const Eigen::Vector3d endpoint1 = center - 0.5 * length * direction;
      const Eigen::Vector3d endpoint2 = center + 0.5 * length * direction;
      const Eigen::Vector3d vel = track.velocity();

      pointcloud_detection::SteelBarInfo bar_msg;
      bar_msg.header = header;
      bar_msg.id = track.id;
      bar_msg.state = track.stateName();
      bar_msg.center.x = center.x();
      bar_msg.center.y = center.y();
      bar_msg.center.z = center.z();
      bar_msg.direction.x = direction.x();
      bar_msg.direction.y = direction.y();
      bar_msg.direction.z = direction.z();
      bar_msg.endpoint_lower.x = endpoint1.x();
      bar_msg.endpoint_lower.y = endpoint1.y();
      bar_msg.endpoint_lower.z = endpoint1.z();
      bar_msg.endpoint_upper.x = endpoint2.x();
      bar_msg.endpoint_upper.y = endpoint2.y();
      bar_msg.endpoint_upper.z = endpoint2.z();
      bar_msg.velocity.x = vel.x();
      bar_msg.velocity.y = vel.y();
      bar_msg.velocity.z = vel.z();
      bar_msg.length = length;
      bar_msg.count = track.point_count;
      info_msg.bars.push_back(bar_msg);
    }

    for (int removed_track_id : removed_track_ids) {
      visualization_msgs::Marker cube_delete;
      cube_delete.header = header;
      cube_delete.ns = "steel_bar_box";
      cube_delete.id = removed_track_id;
      cube_delete.action = visualization_msgs::Marker::DELETE;
      markers.markers.push_back(cube_delete);

      visualization_msgs::Marker text_delete;
      text_delete.header = header;
      text_delete.ns = "steel_bar_text";
      text_delete.id = removed_track_id;
      text_delete.action = visualization_msgs::Marker::DELETE;
      markers.markers.push_back(text_delete);
    }

    marker_pub_.publish(markers);
    info_pub_.publish(info_msg);
  }

  void cloudCb(const sensor_msgs::PointCloud2ConstPtr& msg) {
    // cloudCb: 处理每一帧上游分割后的点云，输出钢条候选点云、RViz 标记和结构化信息
    // 1) 反序列化 ROS PointCloud2 到 PCL 点云，并写入滑动窗口缓存
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>());
    pcl::fromROSMsg(*msg, *cloud);

    accumulation_buffer_.push_back(cloud);
    while (static_cast<int>(accumulation_buffer_.size()) > accumulation_frame_count_) {
      accumulation_buffer_.pop_front();
    }

    const bool buffer_full = static_cast<int>(accumulation_buffer_.size()) >= accumulation_frame_count_;
    if (!buffer_full && !publish_before_buffer_full_) {
      ROS_INFO_THROTTLE(2.0, "[pointcloud_steel_bar] buffering frames: %zu/%d",
                        accumulation_buffer_.size(), accumulation_frame_count_);
      return;
    }

    pcl::PointCloud<pcl::PointXYZRGB>::Ptr merged_cloud = mergeAccumulatedCloud();

    // 2) 用 KDTree + 欧式聚类把点云分割成若干簇（聚类）
    //    这里的关键不是“死用固定半径”，而是先估计当前帧的点间稀疏程度，
    //    再把聚类半径放大到一个对稀疏钢条更友好的范围。
    pcl::search::KdTree<pcl::PointXYZRGB>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZRGB>());
    tree->setInputCloud(merged_cloud);

    const double effective_cluster_tolerance = estimateClusterTolerance(merged_cloud);

    std::vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<pcl::PointXYZRGB> ec;
    ec.setClusterTolerance(effective_cluster_tolerance);
    ec.setMinClusterSize(min_cluster_size_);
    ec.setMaxClusterSize(max_cluster_size_);
    ec.setSearchMethod(tree);
    ec.setInputCloud(merged_cloud);
    ec.extract(cluster_indices);

    // 如果启用了自适应聚类，把实际使用的半径打印出来，便于现场调参
    ROS_INFO_THROTTLE(5.0, "[pointcloud_steel_bar] effective_cluster_tolerance=%.3f raw_cluster_tolerance=%.3f",
              effective_cluster_tolerance, cluster_tolerance_);

    pcl::PointCloud<pcl::PointXYZRGB> bar_cloud;

    std::vector<BarDetection> detections;
    detections.reserve(cluster_indices.size());

    // 3) 遍历聚类：对每个簇执行 PCA 判断是否为细长钢条
    for (const auto& cluster : cluster_indices) {
      BarFeature feature;
      // computeBarFeature 包含：计算 centroid、协方差、PCA、投影、尺寸计算和阈值判断
      if (!computeBarFeature(merged_cloud, cluster, feature)) {
        continue;  // 不满足细长条件或数值不稳定则跳过
      }

      BarDetection detection;
      featureToDetection(feature, detection);
      detections.push_back(detection);

      // 输出点云仍保留“当前帧候选点”，方便 RViz 中查看原始检测密度；
      // 轨迹层只负责平滑 marker / text / info，不直接改变点云本体。
      const std_msgs::ColorRGBA color = toColorMsg(colorForIndex(static_cast<int>(detections.size() - 1)));
      for (int index : cluster.indices) {
        const auto& point = merged_cloud->points[static_cast<std::size_t>(index)];
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
          continue;
        }
        pushColoredPoint(point, color, bar_cloud);
      }
    }

    const std::vector<int> removed_track_ids = updateTracks(detections, dt_);

    // 轨迹层统一发布 marker/info；点云输出保留当前帧的候选点，避免下游话题语义改变
    publishTracks(msg->header, removed_track_ids);

    sensor_msgs::PointCloud2 output_msg;
    pcl::toROSMsg(bar_cloud, output_msg);
    output_msg.header = msg->header;
    output_pub_.publish(output_msg);

    ROS_INFO_THROTTLE(5.0, "[pointcloud_steel_bar] input_pts=%zu clusters=%zu tracks=%zu output_pts=%zu",
                      merged_cloud->size(), cluster_indices.size(), tracks_.size(), bar_cloud.size());
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber sub_;
  ros::Publisher output_pub_;
  ros::Publisher marker_pub_;
  ros::Publisher info_pub_;

  std::string input_topic_;
  std::string output_topic_;
  std::string marker_topic_;
  std::string info_topic_;
  int queue_size_ = 1;
  int accumulation_frame_count_ = 5;
  bool publish_before_buffer_full_ = true;

  double cluster_tolerance_ = 0.25;
  bool enable_adaptive_clustering_ = true;
  double adaptive_cluster_tolerance_scale_ = 2.5;
  double adaptive_cluster_tolerance_max_ = 0.35;
  int min_cluster_size_ = 20;
  int max_cluster_size_ = 100000;

  double min_length_ = 0.60;
  double max_cross_section_extent_ = 0.25;
  double min_elongation_ratio_ = 4.0;
  double box_padding_ = 0.05;
  double track_association_distance_ = 0.50;
  int confirm_hits_ = 3;
  int max_missed_frames_ = 2;
  double static_velocity_threshold_ = 0.03;
  double moving_velocity_threshold_ = 0.10;
  int static_confirm_frames_ = 3;
  int motion_confirm_frames_ = 2;
  double process_noise_ = 0.4;
  double measurement_noise_ = 0.05;
  double size_smoothing_alpha_ = 0.20;
  double min_box_size_ = 0.04;
  int next_track_id_ = 1;

  std::deque<pcl::PointCloud<pcl::PointXYZRGB>::Ptr> accumulation_buffer_;
  double dt_ = 0.1;
  std::map<int, Track> tracks_;
};

int main(int argc, char** argv) {
  // main: 初始化 ROS 节点并进入 spin 循环
  // 该节点使用匿名名（AnonymousName），方便同时启动多个实例用于调试
  ros::init(argc, argv, "pointcloud_steel_bar", ros::init_options::AnonymousName);
  SteelBarSegmentNode node;
  ros::spin();
  return 0;
}