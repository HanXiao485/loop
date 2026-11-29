#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/approximate_voxel_grid.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <mutex>

/**
 * @brief 点云降采样节点（支持输出频率设置 + 等级设置）
 */

class DownsamplingNode {
public:
  DownsamplingNode() : nh_(), pnh_("~") {
    pnh_.param<std::string>("input_topic", input_topic_, std::string("/pointcloud2"));
    pnh_.param<std::string>("output_topic", output_topic_, std::string("/pointcloud2_downsampling"));
    pnh_.param<int>("queue_size", queue_size_, 5);
    pnh_.param<bool>("approximate", approximate_, false);

    // 新增：等级参数（0~5）；0 表示不滤波
    pnh_.param<int>("leaf_level", leaf_level_, 0);

    double leaf = 0.05;
    pnh_.param("leaf_size", leaf, 0.05);
    pnh_.param("leaf_size_x", leaf_size_x_, leaf);
    pnh_.param("leaf_size_y", leaf_size_y_, leaf);
    pnh_.param("leaf_size_z", leaf_size_z_, leaf);

    applyLevelIfAny();

    if (leaf_level_ != 0) {
      sanitizeLeaf(leaf_size_x_, "leaf_size_x");
      sanitizeLeaf(leaf_size_y_, "leaf_size_y");
      sanitizeLeaf(leaf_size_z_, "leaf_size_z");
    }

    pnh_.param("output_rate_hz", output_rate_hz_, 10.0);
    pub_ = nh_.advertise<sensor_msgs::PointCloud2>(output_topic_, 1, false);
    sub_ = nh_.subscribe(input_topic_, queue_size_, &DownsamplingNode::cloudCb, this);

    if (output_rate_hz_ > 0.0) {
      timer_ = nh_.createTimer(ros::Duration(1.0 / output_rate_hz_), &DownsamplingNode::onTimer, this);
      ROS_INFO("[pointcloud2_downsampling] Use timer at %.2f Hz", output_rate_hz_);
    } else {
      ROS_INFO("[pointcloud2_downsampling] No throttling (publish at input rate)");
    }

    if (leaf_level_ == 0) {
      ROS_WARN("[pointcloud2_downsampling] leaf_level=0 -> bypass filtering (passthrough).");
    } else if (leaf_level_ >= 1 && leaf_level_ <= 5) {
      ROS_INFO("[pointcloud2_downsampling] use leaf_level=%d -> leaf=(%.3f, %.3f, %.3f) m",
               leaf_level_, leaf_size_x_, leaf_size_y_, leaf_size_z_);
    }

    ROS_INFO("[pointcloud2_downsampling] approximate=%s, queue_size=%d",
             approximate_ ? "true" : "false", queue_size_);
    ROS_INFO("[pointcloud2_downsampling] input: %s -> output: %s",
             input_topic_.c_str(), output_topic_.c_str());
  }

private:
  void applyLevelIfAny() {
    if (leaf_level_ < 1 || leaf_level_ > 5) return;
    // 等级映射
    const double lut[6] = {
      0.0,   // 
      0.10,  // level 1
      0.15,  // level 2
      0.20,  // level 3
      0.25,  // level 4
      0.30   // level 5
    };
    const double sz = lut[leaf_level_];
    leaf_size_x_ = sz;
    leaf_size_y_ = sz;
    leaf_size_z_ = sz;

    ROS_WARN("[pointcloud2_downsampling] leaf_level=%d overrides leaf_size(_x/_y/_z) to %.2f m",
             leaf_level_, sz);
  }

  void sanitizeLeaf(double &v, const char* name) {
    const double kEps = 1e-4;
    if (v <= 0.0) {
      ROS_WARN("[pointcloud2_downsampling] %s <= 0, clamp to %.4f", name, kEps);
      v = kEps;
    }
  }

  void cloudCb(const sensor_msgs::PointCloud2ConstPtr& msg) {
    {
      std::lock_guard<std::mutex> lk(mutex_);
      last_msg_ = msg;
    }

    if (output_rate_hz_ <= 0.0) {
      publishFiltered(msg);
    }
  }

  void onTimer(const ros::TimerEvent&) {

    sensor_msgs::PointCloud2ConstPtr msg;
    {
      std::lock_guard<std::mutex> lk(mutex_);
      msg = last_msg_;
    }
    if (msg) {
      publishFiltered(msg);
    }
  }

  void publishFiltered(const sensor_msgs::PointCloud2ConstPtr& in) {
    if (leaf_level_ == 0) {
      sensor_msgs::PointCloud2 out = *in;
      pub_.publish(out);

      // 日志
      static ros::Time last_log_passthrough;
      const ros::Time now = ros::Time::now();
      if ((now - last_log_passthrough).toSec() > 5.0) {
        ROS_INFO("[pointcloud2_downsampling] (Passthrough) pts: %u",
                 in->width * in->height);
        last_log_passthrough = now;
      }
      return;
    }

    if (approximate_) {
      // 需要具体点类型
      bool has_intensity = false;
      for (const auto &f : in->fields) {
        if (f.name == "intensity") { has_intensity = true; break; }
      }

      if (has_intensity) {
        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_xyzi(new pcl::PointCloud<pcl::PointXYZI>());
        pcl::fromROSMsg(*in, *cloud_xyzi);

        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_xyzi_filtered(new pcl::PointCloud<pcl::PointXYZI>());
        pcl::ApproximateVoxelGrid<pcl::PointXYZI> vg;
        vg.setInputCloud(cloud_xyzi);
        vg.setLeafSize(static_cast<float>(leaf_size_x_),
                       static_cast<float>(leaf_size_y_),
                       static_cast<float>(leaf_size_z_));
        vg.filter(*cloud_xyzi_filtered);

        sensor_msgs::PointCloud2 out_msg;
        pcl::toROSMsg(*cloud_xyzi_filtered, out_msg);
        out_msg.header = in->header;
        pub_.publish(out_msg);

        static ros::Time last_log;
        const ros::Time now = ros::Time::now();
        if ((now - last_log).toSec() > 5.0) {
          ROS_INFO("[pointcloud2_downsampling] (Approx/XYZI) pts: %u -> %u, leaf=(%.3f,%.3f,%.3f)",
                   in->width * in->height,
                   out_msg.width * out_msg.height,
                   leaf_size_x_, leaf_size_y_, leaf_size_z_);
          last_log = now;
        }
        return;
      } else {
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_xyz(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::fromROSMsg(*in, *cloud_xyz);

        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_xyz_filtered(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::ApproximateVoxelGrid<pcl::PointXYZ> vg;
        vg.setInputCloud(cloud_xyz);
        vg.setLeafSize(static_cast<float>(leaf_size_x_),
                       static_cast<float>(leaf_size_y_),
                       static_cast<float>(leaf_size_z_));
        vg.filter(*cloud_xyz_filtered);

        sensor_msgs::PointCloud2 out_msg;
        pcl::toROSMsg(*cloud_xyz_filtered, out_msg);
        out_msg.header = in->header;
        pub_.publish(out_msg);

        static ros::Time last_log;
        const ros::Time now = ros::Time::now();
        if ((now - last_log).toSec() > 5.0) {
          ROS_INFO("[pointcloud2_downsampling] (Approx/XYZ) pts: %u -> %u, leaf=(%.3f,%.3f,%.3f)",
                   in->width * in->height,
                   out_msg.width * out_msg.height,
                   leaf_size_x_, leaf_size_y_, leaf_size_z_);
          last_log = now;
        }
        return;
      }
    }

    // 精确体素滤波
    pcl::PCLPointCloud2::Ptr cloud(new pcl::PCLPointCloud2());
    pcl_conversions::toPCL(*in, *cloud);
    pcl::PCLPointCloud2::Ptr cloud_filtered(new pcl::PCLPointCloud2());

    pcl::VoxelGrid<pcl::PCLPointCloud2> vg;
    vg.setInputCloud(cloud);
    vg.setLeafSize(leaf_size_x_, leaf_size_y_, leaf_size_z_);
    vg.setDownsampleAllData(true);
    vg.filter(*cloud_filtered);

    sensor_msgs::PointCloud2 out;
    pcl_conversions::fromPCL(*cloud_filtered, out);
    out.header = in->header;
    pub_.publish(out);

    static ros::Time last_log;
    const ros::Time now = ros::Time::now();
    if ((now - last_log).toSec() > 5.0) {
      ROS_INFO("[pointcloud2_downsampling] (VoxelGrid/PCL2) pts: %u -> %u, leaf=(%.3f,%.3f,%.3f)",
               in->width * in->height,
               out.width * out.height,
               leaf_size_x_, leaf_size_y_, leaf_size_z_);
      last_log = now;
    }
  }

private:
  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber sub_;
  ros::Publisher pub_;
  ros::Timer timer_;
  std::mutex mutex_;
  sensor_msgs::PointCloud2ConstPtr last_msg_;
  std::string input_topic_;
  std::string output_topic_;

  int queue_size_ = 5;
  bool approximate_ = false;
  int leaf_level_ = 0;
  double leaf_size_x_ = 0.05, leaf_size_y_ = 0.05, leaf_size_z_ = 0.05;
  double output_rate_hz_ = 10.0;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "pointcloud2_downsampling", ros::init_options::AnonymousName);
  DownsamplingNode node;
  ros::spin();
  return 0;
}

