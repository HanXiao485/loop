#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/PointField.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/common/io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/extract_indices.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>
#include <set>

#include <xmlrpcpp/XmlRpcValue.h>

// -----------------------------------------------------------------------------
// Cylinder3D 分割节点
// -----------------------------------------------------------------------------
// 程序说明：
// - 使用极坐标网格（距离 x 方位）汇总每个单元的统计量，
//   基于高度变化和邻域上下文将单元标记为地面 / 噪声 / 障碍候选。
// - 输入：`sensor_msgs::PointCloud2`（支持 PointXYZ 与 PointXYZI）。
// - 输出：带颜色的 `sensor_msgs::PointCloud2`，RGB 通道表示语义标签（在 RViz 中将 Color Transformer 设为 RGB8 以可视化）。
// - 参数位于节点私有命名空间（~），通过 ROS 参数调整网格与阈值（如 range_resolution、azimuth_resolution_deg、elevation_diff_threshold 等）。
// -----------------------------------------------------------------------------

namespace {

enum class GridType {
  UNKNOWN = 0,
  NOISE = 1,
  GROUND = 2,
  UNKNOWN_OBSTACLE = 3,
  OBSTACLE = 4
};

struct GridCell {
  double max_height = std::numeric_limits<double>::lowest();
  double min_height = std::numeric_limits<double>::max();
  double sum_height = 0.0;
  int count = 0;
  GridType label = GridType::UNKNOWN;
  std::vector<int> point_indices;
};

struct NeighborStats {
  double unknown_ratio = 0.0;
  double noise_ratio = 0.0;
  double ground_ratio = 0.0;
  double obstacle_ratio = 0.0;
};

inline int clampIndex(int value, int lower, int upper) {
  return std::max(lower, std::min(value, upper));
}

inline std::size_t cellIndex(int range_index, int azimuth_index, int azimuth_bins) {
  return static_cast<std::size_t>(range_index) * static_cast<std::size_t>(azimuth_bins) +
         static_cast<std::size_t>(azimuth_index);
}

bool hasField(const sensor_msgs::PointCloud2& msg, const std::string& name) {
  for (const auto& field : msg.fields) {
    if (field.name == name) {
      return true;
    }
  }
  return false;
}

struct Color {
  uint8_t r;
  uint8_t g;
  uint8_t b;
};

Color colorForLabel(GridType label) {
  switch (label) {
    case GridType::GROUND:
      return Color{0, 255, 0};
    case GridType::NOISE:
      return Color{0, 128, 255};
    case GridType::UNKNOWN_OBSTACLE:
    case GridType::OBSTACLE:
      return Color{255, 0, 0};
    case GridType::UNKNOWN:
    default:
      return Color{180, 180, 180};
  }
}

std::string labelName(GridType label) {
  switch (label) {
    case GridType::GROUND:
      return "ground";
    case GridType::NOISE:
      return "noise";
    case GridType::UNKNOWN_OBSTACLE:
      return "unknown_obstacle";
    case GridType::OBSTACLE:
      return "obstacle";
    case GridType::UNKNOWN:
    default:
      return "unknown";
  }
}

std::set<std::string> defaultPublishLabels() {
  return {"ground", "noise", "unknown_obstacle", "obstacle", "unknown"};
}

template <typename PointT>
void pushColoredPoint(const PointT& source_point,
                      const Color& color,
                      pcl::PointCloud<pcl::PointXYZRGB>& colored_cloud) {
  pcl::PointXYZRGB point;
  point.x = source_point.x;
  point.y = source_point.y;
  point.z = source_point.z;
  point.r = color.r;
  point.g = color.g;
  point.b = color.b;
  colored_cloud.push_back(point);
}

class Cylinder3DSegmentNode {
 public:
  Cylinder3DSegmentNode() : nh_(), pnh_("~") {
    // 读取配置参数。以下参数控制网格分辨率以及用于判定地面/障碍的启发式规则。
    // 该参数通过 ROS 参数暴露以便在无需重新编译的情况下进行调参和试验。
    pnh_.param<std::string>("input_topic", input_topic_, std::string("/cloud_registered"));
    pnh_.param<std::string>("output_topic", output_topic_, std::string("/cloud_registered_segmented"));
    pnh_.param<int>("queue_size", queue_size_, 1);

    pnh_.param<double>("max_range", max_range_, 100.0);
    pnh_.param<double>("min_range", min_range_, 0.1);
    pnh_.param<double>("range_resolution", range_resolution_, 0.5);
    pnh_.param<double>("azimuth_resolution_deg", azimuth_resolution_deg_, 1.0);
    pnh_.param<int>("search_ksize", search_ksize_, 1);

    pnh_.param<int>("quantity_threshold", quantity_threshold_, 2);
    pnh_.param<double>("elevation_diff_threshold", elevation_diff_threshold_, 0.25);
    pnh_.param<double>("angle_threshold_deg", angle_threshold_deg_, 10.0);
    pnh_.param<double>("lidar_height", lidar_height_, 1.8);

    pnh_.param<bool>("publish_ground_cloud", publish_ground_cloud_, false);
    pnh_.param<bool>("publish_noise_cloud", publish_noise_cloud_, false);

    XmlRpc::XmlRpcValue publish_labels_param;
    if (pnh_.getParam("publish_labels", publish_labels_param) &&
        publish_labels_param.getType() == XmlRpc::XmlRpcValue::TypeArray) {
      for (int i = 0; i < publish_labels_param.size(); ++i) {
        if (publish_labels_param[i].getType() == XmlRpc::XmlRpcValue::TypeString) {
          publish_label_set_.insert(static_cast<std::string>(publish_labels_param[i]));
        }
      }
    }

    if (publish_label_set_.empty()) {
      pnh_.param<bool>("include_ground_in_output", include_ground_in_output_, true);
      publish_label_set_ = defaultPublishLabels();
      if (!include_ground_in_output_) {
        publish_label_set_.erase("ground");
      }
    }

    // 从配置文件读取高度裁剪范围，超出该范围的点在发布前会被丢弃。
    pnh_.param<double>("height_min", height_min_, -0.5);
    pnh_.param<double>("height_max", height_max_, 5.0);

    if (range_resolution_ <= 0.0) {
      range_resolution_ = 0.5;
    }
    if (azimuth_resolution_deg_ <= 0.0) {
      azimuth_resolution_deg_ = 1.0;
    }
    if (max_range_ <= min_range_) {
      max_range_ = min_range_ + 1.0;
    }
    if (search_ksize_ < 0) {
      search_ksize_ = 0;
    }

    range_bins_ = std::max(1, static_cast<int>(std::ceil(max_range_ / range_resolution_)));
    azimuth_bins_ = std::max(1, static_cast<int>(std::ceil(360.0 / azimuth_resolution_deg_)));

    segmented_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(output_topic_, 1, false);
    if (publish_ground_cloud_) {
      ground_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(output_topic_ + "_ground", 1, false);
    }
    if (publish_noise_cloud_) {
      noise_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(output_topic_ + "_noise", 1, false);
    }

    sub_ = nh_.subscribe(input_topic_, queue_size_, &Cylinder3DSegmentNode::cloudCallback, this);

    ROS_INFO("[pointcloud_segmentation] input: %s", input_topic_.c_str());
    ROS_INFO("[pointcloud_segmentation] output: %s", output_topic_.c_str());
    ROS_INFO("[pointcloud_segmentation] range_bins=%d azimuth_bins=%d", range_bins_, azimuth_bins_);
    ROS_INFO("[pointcloud_segmentation] max_range=%.2f min_range=%.2f range_resolution=%.2f azimuth_resolution_deg=%.2f",
             max_range_, min_range_, range_resolution_, azimuth_resolution_deg_);
    ROS_INFO("[pointcloud_segmentation] height_min=%.3f height_max=%.3f", height_min_, height_max_);
  }

 private:
  template <typename PointT>
  void segmentAndPublish(const pcl::PointCloud<PointT>& input_cloud,
                         const std_msgs::Header& header) {
    // 针对每个点云消息的高层处理流程：
    // 1) 构建极坐标网格，统计每个单元的最小/最大高度、点索引等 (`buildGrid`)。
    // 2) 使用局部高度差与坡度启发式将每个单元标记为 GROUND/NOISE/UNKNOWN_OBSTACLE (`classifyGrid`)。
    // 3) 将网格级别的标签映射回到逐点标签，并可选地提取单独的 ground/noise 子云 (`classifyPoints`)。
    // 4) 生成颜色化输出点云（颜色表示语义标签）并发布结果。
    if (input_cloud.empty()) {
      sensor_msgs::PointCloud2 empty_msg;
      empty_msg.header = header;
      segmented_pub_.publish(empty_msg);
      return;
    }

    // 先根据高度范围裁剪点云，避免把不在关心高度带的点发布给下游。
    pcl::PointCloud<PointT> cropped_cloud;
    cropped_cloud.reserve(input_cloud.size());
    for (std::size_t i = 0; i < input_cloud.size(); ++i) {
      const auto& pt = input_cloud.points[i];
      const double z = static_cast<double>(pt.z);
      if (z < height_min_ || z > height_max_) {
        continue;
      }
      cropped_cloud.push_back(pt);
    }

    if (cropped_cloud.empty()) {
      sensor_msgs::PointCloud2 empty_msg;
      empty_msg.header = header;
      segmented_pub_.publish(empty_msg);
      return;
    }

    std::vector<GridCell> grid(static_cast<std::size_t>(range_bins_ * azimuth_bins_));
    buildGrid(cropped_cloud, grid);
    classifyGrid(grid);

    std::vector<int> non_ground_indices;
    std::vector<int> ground_indices;
    std::vector<int> noise_indices;
    std::vector<GridType> point_labels;
    classifyPoints(input_cloud, grid, point_labels, non_ground_indices, ground_indices, noise_indices);

    pcl::PointCloud<pcl::PointXYZRGB> segmented_cloud;
    pcl::PointCloud<PointT> ground_cloud;
    pcl::PointCloud<PointT> noise_cloud;

    segmented_cloud.reserve(cropped_cloud.size());
    for (std::size_t i = 0; i < cropped_cloud.size(); ++i) {
      const GridType label = (i < point_labels.size()) ? point_labels[i] : GridType::UNKNOWN;
      if (!shouldPublishLabel(label)) {
        continue;
      }
      pushColoredPoint(cropped_cloud.points[i], colorForLabel(label), segmented_cloud);
    }
    if (publish_ground_cloud_ && !ground_indices.empty()) {
      pcl::copyPointCloud(cropped_cloud, ground_indices, ground_cloud);
    }
    if (publish_noise_cloud_ && !noise_indices.empty()) {
      pcl::copyPointCloud(cropped_cloud, noise_indices, noise_cloud);
    }

    sensor_msgs::PointCloud2 segmented_msg;
    pcl::toROSMsg(segmented_cloud, segmented_msg);
    segmented_msg.header = header;
    segmented_pub_.publish(segmented_msg);

    if (publish_ground_cloud_) {
      sensor_msgs::PointCloud2 ground_msg;
      pcl::toROSMsg(ground_cloud, ground_msg);
      ground_msg.header = header;
      ground_pub_.publish(ground_msg);
    }
    if (publish_noise_cloud_) {
      sensor_msgs::PointCloud2 noise_msg;
      pcl::toROSMsg(noise_cloud, noise_msg);
      noise_msg.header = header;
      noise_pub_.publish(noise_msg);
    }

    const ros::Time now = ros::Time::now();
    if ((now - last_log_time_).toSec() > 5.0) {
      ROS_INFO("[pointcloud_segmentation] input_pts=%zu segmented_pts=%zu ground_pts=%zu noise_pts=%zu publish_labels=%zu",
               input_cloud.size(),
               segmented_cloud.size(),
               ground_indices.size(),
               noise_indices.size(),
               publish_label_set_.size());
      last_log_time_ = now;
    }
  }

  template <typename PointT>
  void buildGrid(const pcl::PointCloud<PointT>& input_cloud,
                 std::vector<GridCell>& grid) {
    // 将每个点映射到 (range, azimuth) 网格单元，并更新该单元的统计信息：最小/最大高度、总高度、成员点索引等。
    // 超出配置的 [min_range_, max_range_] 的点在此处被忽略，后续会被标记为噪声。
    for (std::size_t i = 0; i < input_cloud.size(); ++i) {
      const auto& point = input_cloud.points[i];
      const double x = static_cast<double>(point.x);
      const double y = static_cast<double>(point.y);
      const double z = static_cast<double>(point.z);
      const double range = std::sqrt(x * x + y * y);
      if (range < min_range_ || range > max_range_) {
        continue;
      }

      const double azimuth = std::atan2(y, x) * 180.0 / M_PI;
      const int range_index = static_cast<int>(std::floor(range / range_resolution_));
      const int azimuth_index = clampIndex(
          static_cast<int>(std::floor((azimuth + 180.0) / azimuth_resolution_deg_)),
          0, azimuth_bins_ - 1);

      if (range_index < 0 || range_index >= range_bins_) {
        continue;
      }

      GridCell& cell = grid[cellIndex(range_index, azimuth_index, azimuth_bins_)];
      cell.max_height = std::max(cell.max_height, z);
      cell.min_height = std::min(cell.min_height, z);
      cell.sum_height += z;
      cell.count += 1;
      cell.point_indices.push_back(static_cast<int>(i));
    }
  }

  void classifyGrid(std::vector<GridCell>& grid) {
    // 两阶段网格标注：
    // - 第 1 遍（按方位）：沿每个方位射线从近到远遍历，检测突变的高度差（坡度），这些通常指示障碍物边缘。
    // - 第 2 遍（邻域）：使用邻域统计信息细化标签，以减少孤立误判。
    for (int azimuth_index = 0; azimuth_index < azimuth_bins_; ++azimuth_index) {
      bool obstacle_start = false;
      bool first_ray = false;
      double previous_max_height = 0.0;
      int occupied_range_count = 0;

      for (int range_index = 0; range_index < range_bins_; ++range_index) {
        GridCell& cell = grid[cellIndex(range_index, azimuth_index, azimuth_bins_)];
        if (cell.count == 0) {
          cell.label = GridType::UNKNOWN;
          continue;
        }

        const double height_diff = std::fabs(cell.max_height - cell.min_height);
        if (cell.count <= quantity_threshold_) {
          cell.label = GridType::NOISE;
          continue;
        }

        ++occupied_range_count;
        cell.label = (height_diff < elevation_diff_threshold_) ? GridType::GROUND : GridType::UNKNOWN_OBSTACLE;

        if (!first_ray) {
          if (range_index < 5 && cell.max_height > (-lidar_height_ + elevation_diff_threshold_)) {
            cell.label = GridType::UNKNOWN_OBSTACLE;
            obstacle_start = true;
          }
          previous_max_height = cell.max_height;
          first_ray = true;
          continue;
        }

        const double dist = range_resolution_ * static_cast<double>(occupied_range_count);
        const double current_height_diff = std::fabs(cell.max_height - previous_max_height);
        const double current_angle = std::atan2(current_height_diff, dist) * 180.0 / M_PI;

        if (current_angle > angle_threshold_deg_) {
          cell.label = GridType::UNKNOWN_OBSTACLE;
          obstacle_start = true;
        } else if (obstacle_start && current_angle > 0.0) {
          cell.label = GridType::UNKNOWN_OBSTACLE;
        } else if (current_angle < 0.0) {
          cell.label = GridType::GROUND;
          obstacle_start = false;
        }

        previous_max_height = cell.max_height;
      }
    }

    for (int azimuth_index = search_ksize_; azimuth_index < azimuth_bins_ - search_ksize_; ++azimuth_index) {
      for (int range_index = search_ksize_; range_index < range_bins_ - search_ksize_; ++range_index) {
        GridCell& cell = grid[cellIndex(range_index, azimuth_index, azimuth_bins_)];
        if (cell.count == 0 || cell.label == GridType::UNKNOWN) {
          continue;
        }

        const NeighborStats stats = computeNeighborStats(grid, range_index, azimuth_index);
        if (cell.label == GridType::NOISE) {
          if (stats.ground_ratio > 0.3) {
            cell.label = GridType::GROUND;
          } else if (stats.obstacle_ratio > 0.2 || stats.noise_ratio > 0.3) {
            cell.label = GridType::UNKNOWN_OBSTACLE;
          }
        } else if (cell.label == GridType::GROUND) {
          if ((cell.max_height - cell.min_height) >= elevation_diff_threshold_ &&
              stats.obstacle_ratio > 0.3) {
            cell.label = GridType::UNKNOWN_OBSTACLE;
          }
        }
      }
    }
  }

  NeighborStats computeNeighborStats(const std::vector<GridCell>& grid,
                                     int range_index,
                                     int azimuth_index) const {
    NeighborStats stats;
    const int window = 2 * search_ksize_ + 1;
    const int total_cells = window * window;

    for (int dr = -search_ksize_; dr <= search_ksize_; ++dr) {
      const int rr = range_index + dr;
      if (rr < 0 || rr >= range_bins_) {
        continue;
      }
      for (int da = -search_ksize_; da <= search_ksize_; ++da) {
        const int aa = (azimuth_index + da + azimuth_bins_) % azimuth_bins_;
        const GridCell& neighbor = grid[cellIndex(rr, aa, azimuth_bins_)];
        switch (neighbor.label) {
          case GridType::UNKNOWN:
            stats.unknown_ratio += 1.0;
            break;
          case GridType::NOISE:
            stats.noise_ratio += 1.0;
            break;
          case GridType::GROUND:
            stats.ground_ratio += 1.0;
            break;
          case GridType::UNKNOWN_OBSTACLE:
          case GridType::OBSTACLE:
            stats.obstacle_ratio += 1.0;
            break;
        }
      }
    }

    const double denom = std::max(1, total_cells);
    stats.unknown_ratio /= denom;
    stats.noise_ratio /= denom;
    stats.ground_ratio /= denom;
    stats.obstacle_ratio /= denom;
    return stats;
  }

  template <typename PointT>
  void classifyPoints(const pcl::PointCloud<PointT>& input_cloud,
                      const std::vector<GridCell>& grid,
                      std::vector<GridType>& point_labels,
                      std::vector<int>& non_ground_indices,
                      std::vector<int>& ground_indices,
                      std::vector<int>& noise_indices) const {
    // 将网格级别标签转换回逐点标签。函数填充 `point_labels`，并返回便于提取 ground/noise 子云的索引列表（如果参数请求）。
    // 此处启发式方法较为简单 —— 若需更鲁棒的地面分离，后续可以替换为平面拟合或局部 RANSAC。
    point_labels.resize(input_cloud.size(), GridType::UNKNOWN);
    for (std::size_t i = 0; i < input_cloud.size(); ++i) {
      const auto& point = input_cloud.points[i];
      const double x = static_cast<double>(point.x);
      const double y = static_cast<double>(point.y);
      const double z = static_cast<double>(point.z);
      const double range = std::sqrt(x * x + y * y);
      if (range < min_range_ || range > max_range_) {
        noise_indices.push_back(static_cast<int>(i));
        point_labels[i] = GridType::NOISE;
        continue;
      }

      const double azimuth = std::atan2(y, x) * 180.0 / M_PI;
      const int range_index = static_cast<int>(std::floor(range / range_resolution_));
      const int azimuth_index = clampIndex(
          static_cast<int>(std::floor((azimuth + 180.0) / azimuth_resolution_deg_)),
          0, azimuth_bins_ - 1);

      if (range_index < 0 || range_index >= range_bins_) {
        noise_indices.push_back(static_cast<int>(i));
        point_labels[i] = GridType::NOISE;
        continue;
      }

      const GridCell& cell = grid[cellIndex(range_index, azimuth_index, azimuth_bins_)];
      switch (cell.label) {
        case GridType::GROUND:
          if (std::fabs(z - cell.max_height) < elevation_diff_threshold_) {
            non_ground_indices.push_back(static_cast<int>(i));
            point_labels[i] = GridType::GROUND;
          } else {
            ground_indices.push_back(static_cast<int>(i));
            point_labels[i] = GridType::GROUND;
          }
          break;
        case GridType::UNKNOWN_OBSTACLE:
          if (std::fabs(z - cell.min_height) < (elevation_diff_threshold_ - 0.1)) {
            ground_indices.push_back(static_cast<int>(i));
            point_labels[i] = GridType::GROUND;
          } else if (std::fabs(z - cell.min_height) > 5.0) {
            noise_indices.push_back(static_cast<int>(i));
            point_labels[i] = GridType::NOISE;
          } else {
            non_ground_indices.push_back(static_cast<int>(i));
            point_labels[i] = GridType::UNKNOWN_OBSTACLE;
          }
          break;
        case GridType::NOISE:
          noise_indices.push_back(static_cast<int>(i));
          point_labels[i] = GridType::NOISE;
          break;
        case GridType::UNKNOWN:
        case GridType::OBSTACLE:
        default:
          non_ground_indices.push_back(static_cast<int>(i));
          point_labels[i] = GridType::UNKNOWN_OBSTACLE;
          break;
      }
    }
  }

  bool shouldPublishLabel(GridType label) const {
    return publish_label_set_.find(labelName(label)) != publish_label_set_.end();
  }

  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& msg) {
    // 某些 LIDAR 驱动会发布 `intensity` 通道。我们检查消息字段以决定反序列化成 `PointXYZI` 还是 `PointXYZ`。
    // 提升程序鲁棒性。
    if (hasField(*msg, "intensity")) {
      pcl::PointCloud<pcl::PointXYZI> cloud;
      pcl::fromROSMsg(*msg, cloud);
      segmentAndPublish(cloud, msg->header);
    } else {
      pcl::PointCloud<pcl::PointXYZ> cloud;
      pcl::fromROSMsg(*msg, cloud);
      segmentAndPublish(cloud, msg->header);
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber sub_;
  ros::Publisher segmented_pub_;
  ros::Publisher ground_pub_;
  ros::Publisher noise_pub_;
  ros::Time last_log_time_;

  std::string input_topic_;
  std::string output_topic_;
  int queue_size_ = 1;

  double max_range_ = 100.0;
  double min_range_ = 0.1;
  double range_resolution_ = 0.5;
  double azimuth_resolution_deg_ = 1.0;
  int search_ksize_ = 1;

  int quantity_threshold_ = 2;
  double elevation_diff_threshold_ = 0.25;
  double angle_threshold_deg_ = 10.0;
  double lidar_height_ = 1.8;
  double height_min_ = -0.5;
  double height_max_ = 5.0;

  bool publish_ground_cloud_ = false;
  bool publish_noise_cloud_ = false;
  bool include_ground_in_output_ = true;
  std::set<std::string> publish_label_set_;

  int range_bins_ = 1;
  int azimuth_bins_ = 1;
};

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "pointcloud_segmentation", ros::init_options::AnonymousName);
  Cylinder3DSegmentNode node;
  ros::spin();
  return 0;
}
