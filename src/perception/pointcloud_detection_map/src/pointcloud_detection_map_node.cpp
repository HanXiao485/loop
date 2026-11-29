#include <ros/ros.h>

#include <geometry_msgs/Point.h>
#include <geometry_msgs/Vector3.h>
#include <sensor_msgs/PointCloud2.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include <pointcloud_detection_map/SteelBarInfo.h>
#include <pointcloud_detection_map/SteelBarInfoArray.h>

#include <pcl/common/common.h>
#include <pcl/common/centroid.h>
#include <pcl/common/eigen.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/ModelCoefficients.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl_conversions/pcl_conversions.h>

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <ctime>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace {

constexpr double kMinDirectionNorm = 1e-6;

geometry_msgs::Point toPointMsg(const Eigen::Vector3d& point) {
  geometry_msgs::Point msg;
  msg.x = point.x();
  msg.y = point.y();
  msg.z = point.z();
  return msg;
}

geometry_msgs::Vector3 toVectorMsg(const Eigen::Vector3d& vector) {
  geometry_msgs::Vector3 msg;
  msg.x = vector.x();
  msg.y = vector.y();
  msg.z = vector.z();
  return msg;
}

Eigen::Quaterniond rotationFromZAxis(const Eigen::Vector3d& direction) {
  const Eigen::Vector3d z_axis(0.0, 0.0, 1.0);
  Eigen::Vector3d axis = z_axis.cross(direction);
  const double axis_norm = axis.norm();
  if (axis_norm < kMinDirectionNorm) {
    if (z_axis.dot(direction) > 0.0) {
      return Eigen::Quaterniond::Identity();
    }
    return Eigen::Quaterniond(Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()));
  }

  axis /= axis_norm;
  const double cosine = std::max(-1.0, std::min(1.0, z_axis.dot(direction)));
  const double angle = std::acos(cosine);
  return Eigen::Quaterniond(Eigen::AngleAxisd(angle, axis));
}

struct SteelBarCandidate {
  int cluster_id = -1;
  Eigen::Vector3d direction = Eigen::Vector3d::UnitZ();
  Eigen::Vector3d start = Eigen::Vector3d::Zero();
  Eigen::Vector3d end = Eigen::Vector3d::Zero();
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  Eigen::Vector3d bbox_size = Eigen::Vector3d::Zero();
  double length = 0.0;
  double radius_hint = 0.0;
  int count = 0;
  pcl::PointIndices indices;
};

}  // namespace

class PointcloudDetectionMapNode {
 public:
  PointcloudDetectionMapNode() : nh_(), pnh_("~") {
    pnh_.param<std::string>("pcd_path", pcd_path_,
                            std::string("/home/nv/ROS1/ifc_plus/src/localization/FAST_LIO_LOCALIZATION/PCD/map0625.pcd"));
    pnh_.param<std::string>("marker_topic", marker_topic_, std::string("/steel_bar_markers"));
    pnh_.param<std::string>("info_topic", info_topic_, std::string("/steel_bar_info"));
    pnh_.param<std::string>("debug_cloud_topic", debug_cloud_topic_, std::string("/steel_bar_cloud"));
    pnh_.param<std::string>("frame_id", frame_id_, std::string("map"));

    pnh_.param<bool>("enable_voxel_filter", enable_voxel_filter_, true);
    pnh_.param<double>("voxel_leaf_size", voxel_leaf_size_, 0.02);
    pnh_.param<int>("mean_k", mean_k_, 20);
    pnh_.param<double>("stddev_mul_thresh", stddev_mul_thresh_, 2.0);

    pnh_.param<bool>("enable_ground_removal", enable_ground_removal_, true);
    pnh_.param<double>("ground_distance_threshold", ground_distance_threshold_, 0.10);
    pnh_.param<int>("ground_ransac_n", ground_ransac_n_, 3);
    pnh_.param<int>("ground_num_iterations", ground_num_iterations_, 1000);

    pnh_.param<double>("cluster_tolerance", cluster_tolerance_, 0.08);
    pnh_.param<int>("min_cluster_size", min_cluster_size_, 120);
    pnh_.param<int>("max_cluster_size", max_cluster_size_, 15000);
    pnh_.param<bool>("enable_recursive_cluster_split", enable_recursive_cluster_split_, true);
    pnh_.param<double>("split_cluster_tolerance_scale", split_cluster_tolerance_scale_, 0.6);
    pnh_.param<double>("min_split_cluster_tolerance", min_split_cluster_tolerance_, 0.02);
    pnh_.param<int>("max_split_depth", max_split_depth_, 2);
    pnh_.param<int>("split_min_cluster_size", split_min_cluster_size_, 600);

    pnh_.param<double>("line_distance_threshold", line_distance_threshold_, 0.03);
    pnh_.param<int>("line_num_iterations", line_num_iterations_, 500);
    pnh_.param<double>("max_vertical_angle_deg", max_vertical_angle_deg_, 60.0);
    pnh_.param<double>("min_length", min_length_, 0.30);
    pnh_.param<double>("max_radius_hint", max_radius_hint_, 0.30);
    pnh_.param<double>("marker_line_width", marker_line_width_, 0.05);
    pnh_.param<double>("marker_endpoint_radius", marker_endpoint_radius_, 0.10);
    pnh_.param<bool>("publish_debug_cloud", publish_debug_cloud_, true);

    info_pub_ = nh_.advertise<pointcloud_detection_map::SteelBarInfoArray>(info_topic_, 1, true);
    marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>(marker_topic_, 1, true);
    debug_cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(debug_cloud_topic_, 1, true);

    ROS_INFO("[pointcloud_detection_map] pcd=%s marker=%s info=%s debug_cloud=%s frame=%s",
             pcd_path_.c_str(), marker_topic_.c_str(), info_topic_.c_str(),
             debug_cloud_topic_.c_str(), frame_id_.c_str());

    processStaticMap();
  }

 private:
  using PointT = pcl::PointXYZI;
  using CloudT = pcl::PointCloud<PointT>;

  void processStaticMap() {
    CloudT::Ptr raw_cloud(new CloudT);
    if (pcl::io::loadPCDFile<PointT>(pcd_path_, *raw_cloud) != 0) {
      ROS_ERROR("[pointcloud_detection_map] failed to load PCD file: %s", pcd_path_.c_str());
      publishEmpty(makeHeader());
      return;
    }

    ROS_INFO("[pointcloud_detection_map] loaded %zu points from %s", raw_cloud->size(), pcd_path_.c_str());
    if (raw_cloud->empty()) {
      publishEmpty(makeHeader());
      return;
    }

    CloudT::Ptr filtered_cloud = preprocess(raw_cloud);
    if (filtered_cloud->empty()) {
      publishEmpty(makeHeader());
      return;
    }

    CloudT::Ptr nonground_cloud = removeGround(filtered_cloud);
    if (nonground_cloud->empty()) {
      publishEmpty(makeHeader());
      return;
    }

    std::vector<SteelBarCandidate> detections = detectSteelBars(nonground_cloud);
    ROS_INFO("[pointcloud_detection_map] detected %zu steel bar candidates", detections.size());
    for (const SteelBarCandidate& candidate : detections) {
      ROS_INFO("[pointcloud_detection_map] id=%d center=(%.3f, %.3f, %.3f) start=(%.3f, %.3f, %.3f) end=(%.3f, %.3f, %.3f) length=%.3f radius=%.3f points=%d",
               candidate.cluster_id,
               candidate.center.x(), candidate.center.y(), candidate.center.z(),
               candidate.start.x(), candidate.start.y(), candidate.start.z(),
               candidate.end.x(), candidate.end.y(), candidate.end.z(),
               candidate.length, candidate.radius_hint, candidate.count);
    }
    publishDetections(makeHeader(), nonground_cloud, detections);
  }

  std_msgs::Header makeHeader() const {
    std_msgs::Header header;
    header.stamp = ros::Time::now();
    header.frame_id = frame_id_;
    return header;
  }

  CloudT::Ptr preprocess(const CloudT::Ptr& cloud) const {
    CloudT::Ptr current(new CloudT(*cloud));

    if (enable_voxel_filter_) {
      const double safe_leaf_size = computeSafeLeafSize(current, voxel_leaf_size_);
      pcl::VoxelGrid<PointT> voxel_filter;
      voxel_filter.setInputCloud(current);
      voxel_filter.setLeafSize(safe_leaf_size, safe_leaf_size, safe_leaf_size);
      CloudT::Ptr downsampled(new CloudT);
      voxel_filter.filter(*downsampled);
      current = downsampled;
    }

    if (current->empty()) {
      return current;
    }

    pcl::StatisticalOutlierRemoval<PointT> sor;
    sor.setInputCloud(current);
    sor.setMeanK(std::max(2, mean_k_));
    sor.setStddevMulThresh(stddev_mul_thresh_);
    CloudT::Ptr denoised(new CloudT);
    sor.filter(*denoised);
    return denoised;
  }

  double computeSafeLeafSize(const CloudT::Ptr& cloud, double requested_leaf_size) const {
    const double min_leaf_size = std::max(requested_leaf_size, 1e-3);
    if (cloud->empty()) {
      return min_leaf_size;
    }

    PointT min_point;
    PointT max_point;
    pcl::getMinMax3D(*cloud, min_point, max_point);

    const double extent_x = std::max(0.0, static_cast<double>(max_point.x - min_point.x));
    const double extent_y = std::max(0.0, static_cast<double>(max_point.y - min_point.y));
    const double extent_z = std::max(0.0, static_cast<double>(max_point.z - min_point.z));
    const std::int64_t max_divisions = static_cast<std::int64_t>(std::numeric_limits<int>::max());

    double safe_leaf_size = min_leaf_size;
    while (true) {
      const std::int64_t div_x = static_cast<std::int64_t>(std::floor(extent_x / safe_leaf_size)) + 1;
      const std::int64_t div_y = static_cast<std::int64_t>(std::floor(extent_y / safe_leaf_size)) + 1;
      const std::int64_t div_z = static_cast<std::int64_t>(std::floor(extent_z / safe_leaf_size)) + 1;

      if (div_x <= 0 || div_y <= 0 || div_z <= 0) {
        break;
      }

      if (div_x <= max_divisions / div_y && div_x * div_y <= max_divisions / div_z) {
        break;
      }

      safe_leaf_size *= 2.0;
    }

    if (safe_leaf_size > min_leaf_size) {
      ROS_WARN("[pointcloud_detection_map] voxel_leaf_size %.4f is too small for map extents (%.2f, %.2f, %.2f); using %.4f to avoid VoxelGrid index overflow",
               min_leaf_size, extent_x, extent_y, extent_z, safe_leaf_size);
    }
    return safe_leaf_size;
  }

  CloudT::Ptr removeGround(const CloudT::Ptr& cloud) const {
    if (!enable_ground_removal_ || cloud->size() < static_cast<std::size_t>(ground_ransac_n_)) {
      return cloud;
    }

    pcl::SACSegmentation<PointT> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(ground_distance_threshold_);
    seg.setMaxIterations(ground_num_iterations_);
    seg.setInputCloud(cloud);

    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    seg.segment(*inliers, *coefficients);
    if (inliers->indices.empty()) {
      return cloud;
    }

    pcl::ExtractIndices<PointT> extract;
    extract.setInputCloud(cloud);
    extract.setIndices(inliers);
    extract.setNegative(true);
    CloudT::Ptr nonground(new CloudT);
    extract.filter(*nonground);
    return nonground;
  }

  std::vector<pcl::PointIndices> clusterCloud(const CloudT::Ptr& cloud, double tolerance) const {
    std::vector<pcl::PointIndices> clusters;
    if (cloud->empty()) {
      return clusters;
    }

    pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>);
    tree->setInputCloud(cloud);

    pcl::EuclideanClusterExtraction<PointT> extraction;
    extraction.setInputCloud(cloud);
    extraction.setSearchMethod(tree);
    extraction.setClusterTolerance(tolerance);
    extraction.setMinClusterSize(min_cluster_size_);
    extraction.setMaxClusterSize(max_cluster_size_);
    extraction.extract(clusters);
    return clusters;
  }

  CloudT::Ptr extractClusterCloud(const CloudT::Ptr& cloud,
                                  const pcl::PointIndices& cluster) const {
    CloudT::Ptr cluster_cloud(new CloudT);
    cluster_cloud->reserve(cluster.indices.size());
    for (int index : cluster.indices) {
      cluster_cloud->push_back(cloud->points[index]);
    }
    cluster_cloud->width = static_cast<std::uint32_t>(cluster_cloud->size());
    cluster_cloud->height = 1;
    cluster_cloud->is_dense = cloud->is_dense;
    return cluster_cloud;
  }

  pcl::PointIndices remapClusterIndices(const pcl::PointIndices& parent_cluster,
                                        const pcl::PointIndices& child_cluster) const {
    pcl::PointIndices remapped;
    remapped.indices.reserve(child_cluster.indices.size());
    for (int local_index : child_cluster.indices) {
      remapped.indices.push_back(parent_cluster.indices[static_cast<std::size_t>(local_index)]);
    }
    return remapped;
  }

  bool fitLineRansac(const Eigen::MatrixXd& points,
                     Eigen::Vector3d* direction,
                     Eigen::Vector3d* point_on_line) const {
    const int point_count = static_cast<int>(points.rows());
    if (point_count < 2) {
      return false;
    }

    int best_inlier_count = 0;
    Eigen::Vector3d best_direction = Eigen::Vector3d::Zero();
    Eigen::Vector3d best_point = Eigen::Vector3d::Zero();

    for (int iteration = 0; iteration < line_num_iterations_; ++iteration) {
      const int first = std::rand() % point_count;
      int second = std::rand() % point_count;
      if (first == second) {
        second = (second + 1) % point_count;
      }

      Eigen::Vector3d sample_direction = points.row(second) - points.row(first);
      const double norm = sample_direction.norm();
      if (norm < kMinDirectionNorm) {
        continue;
      }
      sample_direction /= norm;

      const Eigen::Vector3d sample_point = points.row(first);
      int inlier_count = 0;
      for (int i = 0; i < point_count; ++i) {
        const Eigen::Vector3d delta = points.row(i) - sample_point.transpose();
        const Eigen::Vector3d projection = sample_point + delta.dot(sample_direction) * sample_direction;
        const double distance = (points.row(i).transpose() - projection).norm();
        if (distance < line_distance_threshold_) {
          ++inlier_count;
        }
      }

      if (inlier_count > best_inlier_count) {
        best_inlier_count = inlier_count;
        best_direction = sample_direction;
        best_point = sample_point;
      }
    }

    if (best_inlier_count < 2) {
      return false;
    }

    Eigen::Vector3d mean = points.colwise().mean();
    Eigen::MatrixXd centered = points.rowwise() - mean.transpose();
    const Eigen::Matrix3d covariance = centered.transpose() * centered / static_cast<double>(point_count);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen_solver(covariance);
    if (eigen_solver.info() != Eigen::Success) {
      return false;
    }

    best_direction = eigen_solver.eigenvectors().col(2).normalized();
    if (best_direction.dot(best_point - mean) < 0.0) {
      best_direction = -best_direction;
    }

    *direction = best_direction;
    *point_on_line = mean;
    return true;
  }

  SteelBarCandidate buildCandidate(const CloudT::Ptr& cloud,
                                   const pcl::PointIndices& cluster,
                                   int cluster_id,
                                   bool* valid) const {
    SteelBarCandidate candidate;
    candidate.cluster_id = cluster_id;
    candidate.indices = cluster;
    candidate.count = static_cast<int>(cluster.indices.size());
    *valid = false;

    if (cluster.indices.size() < 10U) {
      return candidate;
    }

    Eigen::MatrixXd points(cluster.indices.size(), 3);
    for (std::size_t i = 0; i < cluster.indices.size(); ++i) {
      const PointT& point = cloud->points[cluster.indices[i]];
      points(static_cast<Eigen::Index>(i), 0) = point.x;
      points(static_cast<Eigen::Index>(i), 1) = point.y;
      points(static_cast<Eigen::Index>(i), 2) = point.z;
    }

    Eigen::Vector3d direction;
    Eigen::Vector3d point_on_line;
    if (!fitLineRansac(points, &direction, &point_on_line)) {
      return candidate;
    }

    const Eigen::Vector3d z_axis = Eigen::Vector3d::UnitZ();
    const double angle = std::acos(std::max(-1.0, std::min(1.0, std::abs(direction.dot(z_axis)))));
    if (angle > max_vertical_angle_deg_ * M_PI / 180.0) {
      return candidate;
    }

    Eigen::VectorXd t = (points.rowwise() - point_on_line.transpose()) * direction;
    const double t_min = t.minCoeff();
    const double t_max = t.maxCoeff();
    Eigen::Vector3d start = point_on_line + t_min * direction;
    Eigen::Vector3d end = point_on_line + t_max * direction;
    if (start.z() > end.z()) {
      std::swap(start, end);
      direction = -direction;
    }

    const double length = (end - start).norm();
    if (length < min_length_) {
      return candidate;
    }

    double max_radius = 0.0;
    for (int i = 0; i < points.rows(); ++i) {
      const Eigen::Vector3d delta = points.row(i).transpose() - point_on_line;
      const Eigen::Vector3d projection = point_on_line + delta.dot(direction) * direction;
      const double radius = (points.row(i).transpose() - projection).norm();
      max_radius = std::max(max_radius, radius);
    }
    if (max_radius > max_radius_hint_) {
      return candidate;
    }

    const Eigen::Vector3d center = 0.5 * (start + end);
    const Eigen::Vector3d bbox_size(2.0 * max_radius, 2.0 * max_radius, length);

    candidate.direction = direction;
    candidate.start = start;
    candidate.end = end;
    candidate.center = center;
    candidate.length = length;
    candidate.radius_hint = max_radius;
    candidate.bbox_size = bbox_size;
    *valid = true;
    return candidate;
  }

  void appendDetectionsRecursive(const CloudT::Ptr& cloud,
                                 const pcl::PointIndices& cluster,
                                 double tolerance,
                                 int depth,
                                 int* next_candidate_id,
                                 std::vector<SteelBarCandidate>* detections) const {
    bool valid = false;
    SteelBarCandidate candidate = buildCandidate(cloud, cluster, *next_candidate_id, &valid);
    if (valid) {
      ++(*next_candidate_id);
      detections->push_back(candidate);
      return;
    }

    if (!enable_recursive_cluster_split_ || depth >= max_split_depth_ ||
        static_cast<int>(cluster.indices.size()) < split_min_cluster_size_) {
      return;
    }

    const double child_tolerance = std::max(min_split_cluster_tolerance_,
                                            tolerance * split_cluster_tolerance_scale_);
    if (child_tolerance >= tolerance) {
      return;
    }

    CloudT::Ptr cluster_cloud = extractClusterCloud(cloud, cluster);
    const std::vector<pcl::PointIndices> child_clusters = clusterCloud(cluster_cloud, child_tolerance);
    if (child_clusters.size() <= 1) {
      return;
    }

    ROS_INFO("[pointcloud_detection_map] split dense cluster with %zu points at depth %d using tolerance %.3f -> %.3f, produced %zu sub-clusters",
             cluster.indices.size(), depth, tolerance, child_tolerance, child_clusters.size());

    for (const pcl::PointIndices& child_cluster : child_clusters) {
      appendDetectionsRecursive(cloud,
                                remapClusterIndices(cluster, child_cluster),
                                child_tolerance,
                                depth + 1,
                                next_candidate_id,
                                detections);
    }
  }

  std::vector<SteelBarCandidate> detectSteelBars(const CloudT::Ptr& cloud) const {
    std::vector<SteelBarCandidate> detections;
    const std::vector<pcl::PointIndices> clusters = clusterCloud(cloud, cluster_tolerance_);
    detections.reserve(clusters.size());
    int next_candidate_id = 0;
    for (std::size_t i = 0; i < clusters.size(); ++i) {
      appendDetectionsRecursive(cloud,
                                clusters[i],
                                cluster_tolerance_,
                                0,
                                &next_candidate_id,
                                &detections);
    }
    return detections;
  }

  void appendDeleteAllMarker(const std_msgs::Header& header,
                             visualization_msgs::MarkerArray* marker_array) const {
    visualization_msgs::Marker marker;
    marker.header = header;
    marker.ns = "steel_bar";
    marker.id = 0;
    marker.action = visualization_msgs::Marker::DELETEALL;
    marker_array->markers.push_back(marker);
  }

  void appendLineMarker(const std_msgs::Header& header,
                        const SteelBarCandidate& candidate,
                        int id,
                        visualization_msgs::MarkerArray* marker_array) const {
    visualization_msgs::Marker marker;
    marker.header = header;
    marker.ns = "steel_bar_line";
    marker.id = id;
    marker.type = visualization_msgs::Marker::LINE_LIST;
    marker.action = visualization_msgs::Marker::ADD;
    marker.scale.x = marker_line_width_;
    marker.color.r = 0.0f;
    marker.color.g = 1.0f;
    marker.color.b = 0.0f;
    marker.color.a = 1.0f;
    marker.points.push_back(toPointMsg(candidate.start));
    marker.points.push_back(toPointMsg(candidate.end));
    marker_array->markers.push_back(marker);
  }

  void appendEndpointMarker(const std_msgs::Header& header,
                            const Eigen::Vector3d& point,
                            int id,
                            float r,
                            float g,
                            float b,
                            visualization_msgs::MarkerArray* marker_array) const {
    visualization_msgs::Marker marker;
    marker.header = header;
    marker.ns = "steel_bar_endpoint";
    marker.id = id;
    marker.type = visualization_msgs::Marker::SPHERE;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.position = toPointMsg(point);
    marker.pose.orientation.w = 1.0;
    marker.scale.x = marker_endpoint_radius_;
    marker.scale.y = marker_endpoint_radius_;
    marker.scale.z = marker_endpoint_radius_;
    marker.color.r = r;
    marker.color.g = g;
    marker.color.b = b;
    marker.color.a = 0.9f;
    marker_array->markers.push_back(marker);
  }

  void appendBoxMarker(const std_msgs::Header& header,
                       const SteelBarCandidate& candidate,
                       int id,
                       visualization_msgs::MarkerArray* marker_array) const {
    visualization_msgs::Marker marker;
    marker.header = header;
    marker.ns = "steel_bar_box";
    marker.id = id;
    marker.type = visualization_msgs::Marker::CUBE;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.position = toPointMsg(candidate.center);
    const Eigen::Quaterniond orientation = rotationFromZAxis(candidate.direction.normalized());
    marker.pose.orientation.x = orientation.x();
    marker.pose.orientation.y = orientation.y();
    marker.pose.orientation.z = orientation.z();
    marker.pose.orientation.w = orientation.w();
    marker.scale.x = std::max(0.02, candidate.bbox_size.x());
    marker.scale.y = std::max(0.02, candidate.bbox_size.y());
    marker.scale.z = std::max(0.02, candidate.bbox_size.z());
    marker.color.r = 1.0f;
    marker.color.g = 0.65f;
    marker.color.b = 0.0f;
    marker.color.a = 0.25f;
    marker_array->markers.push_back(marker);
  }

  void appendTextMarker(const std_msgs::Header& header,
                        const SteelBarCandidate& candidate,
                        int id,
                        visualization_msgs::MarkerArray* marker_array) const {
    visualization_msgs::Marker marker;
    marker.header = header;
    marker.ns = "steel_bar_text";
    marker.id = id;
    marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.position = toPointMsg(candidate.end + Eigen::Vector3d(0.0, 0.0, 0.20));
    marker.pose.orientation.w = 1.0;
    marker.scale.z = 0.25;
    marker.color.r = 1.0f;
    marker.color.g = 1.0f;
    marker.color.b = 1.0f;
    marker.color.a = 1.0f;
    marker.text = "id=" + std::to_string(candidate.cluster_id) + " z=" + std::to_string(candidate.start.z());
    marker_array->markers.push_back(marker);
  }

  sensor_msgs::PointCloud2 buildDebugCloud(const std_msgs::Header& header,
                                           const CloudT::Ptr& cloud,
                                           const std::vector<SteelBarCandidate>& detections) const {
    pcl::PointCloud<pcl::PointXYZRGB> colored;
    colored.header = cloud->header;

    for (const SteelBarCandidate& candidate : detections) {
      const std::uint8_t red = static_cast<std::uint8_t>(50 + (candidate.cluster_id * 70) % 205);
      const std::uint8_t green = static_cast<std::uint8_t>(80 + (candidate.cluster_id * 90) % 175);
      const std::uint8_t blue = static_cast<std::uint8_t>(120 + (candidate.cluster_id * 110) % 135);
      for (int index : candidate.indices.indices) {
        const PointT& src = cloud->points[index];
        pcl::PointXYZRGB dst;
        dst.x = src.x;
        dst.y = src.y;
        dst.z = src.z;
        dst.r = red;
        dst.g = green;
        dst.b = blue;
        colored.push_back(dst);
      }
    }

    sensor_msgs::PointCloud2 output;
    pcl::toROSMsg(colored, output);
    output.header = header;
    return output;
  }

  void publishEmpty(const std_msgs::Header& input_header) {
    std_msgs::Header header = input_header;
    header.frame_id = frame_id_.empty() ? input_header.frame_id : frame_id_;

    pointcloud_detection_map::SteelBarInfoArray info_array;
    info_array.header = header;
    info_pub_.publish(info_array);

    visualization_msgs::MarkerArray marker_array;
    appendDeleteAllMarker(header, &marker_array);
    marker_pub_.publish(marker_array);
  }

  void publishDetections(const std_msgs::Header& input_header,
                         const CloudT::Ptr& cloud,
                         const std::vector<SteelBarCandidate>& detections) {
    std_msgs::Header header = input_header;
    header.frame_id = frame_id_.empty() ? input_header.frame_id : frame_id_;

    pointcloud_detection_map::SteelBarInfoArray info_array;
    info_array.header = header;

    visualization_msgs::MarkerArray marker_array;
    appendDeleteAllMarker(header, &marker_array);

    int marker_id = 1;
    for (const SteelBarCandidate& candidate : detections) {
      pointcloud_detection_map::SteelBarInfo info;
      info.header = header;
      info.id = candidate.cluster_id;
      info.center = toPointMsg(candidate.center);
      info.endpoint_lower = toPointMsg(candidate.start);
      info.endpoint_upper = toPointMsg(candidate.end);
      info.direction = toVectorMsg(candidate.direction);
      info.length = candidate.length;
      info.radius_hint = candidate.radius_hint;
      info.count = candidate.count;
      info_array.bars.push_back(info);

      appendLineMarker(header, candidate, marker_id++, &marker_array);
      appendEndpointMarker(header, candidate.start, marker_id++, 1.0f, 0.0f, 0.0f, &marker_array);
      appendEndpointMarker(header, candidate.end, marker_id++, 0.0f, 0.0f, 1.0f, &marker_array);
      appendBoxMarker(header, candidate, marker_id++, &marker_array);
      appendTextMarker(header, candidate, marker_id++, &marker_array);
    }

    info_pub_.publish(info_array);
    marker_pub_.publish(marker_array);

    if (publish_debug_cloud_) {
      debug_cloud_pub_.publish(buildDebugCloud(header, cloud, detections));
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Publisher marker_pub_;
  ros::Publisher info_pub_;
  ros::Publisher debug_cloud_pub_;

  std::string pcd_path_;
  std::string marker_topic_;
  std::string info_topic_;
  std::string debug_cloud_topic_;
  std::string frame_id_;

  bool enable_voxel_filter_ = true;
  double voxel_leaf_size_ = 0.02;
  int mean_k_ = 20;
  double stddev_mul_thresh_ = 2.0;

  bool enable_ground_removal_ = true;
  double ground_distance_threshold_ = 0.10;
  int ground_ransac_n_ = 3;
  int ground_num_iterations_ = 1000;

  double cluster_tolerance_ = 0.08;
  int min_cluster_size_ = 120;
  int max_cluster_size_ = 15000;
  bool enable_recursive_cluster_split_ = true;
  double split_cluster_tolerance_scale_ = 0.6;
  double min_split_cluster_tolerance_ = 0.02;
  int max_split_depth_ = 2;
  int split_min_cluster_size_ = 600;

  double line_distance_threshold_ = 0.03;
  int line_num_iterations_ = 500;
  double max_vertical_angle_deg_ = 60.0;
  double min_length_ = 0.30;
  double max_radius_hint_ = 0.30;
  double marker_line_width_ = 0.05;
  double marker_endpoint_radius_ = 0.10;
  bool publish_debug_cloud_ = true;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "pointcloud_detection_map");
  std::srand(static_cast<unsigned int>(std::time(nullptr)));
  PointcloudDetectionMapNode node;
  ros::spin();
  return 0;
}