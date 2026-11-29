#include <geometry_msgs/Point.h>
#include <geometry_msgs/PointStamped.h>
#include <opencv2/core.hpp>
#include <ros/master.h>
#include <ros/message_traits.h>
#include <ros/ros.h>
#include <ros/serialization.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/image_encodings.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Header.h>

#include <algorithm>
#include <boost/array.hpp>
#include <boost/shared_ptr.hpp>
#include <cmath>
#include <cctype>
#include <deque>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

// Minimal wire-compatible definitions for livox_ros_driver/CustomMsg. Keeping these
// local lets this node consume the driver message without adding a package dependency.
namespace livox_wire {

struct CustomPoint {
  uint32_t offset_time = 0;
  float x = 0.0F;
  float y = 0.0F;
  float z = 0.0F;
  uint8_t reflectivity = 0;
  uint8_t tag = 0;
  uint8_t line = 0;
};

struct CustomMsg {
  using Ptr = boost::shared_ptr<CustomMsg>;
  using ConstPtr = boost::shared_ptr<const CustomMsg>;

  std_msgs::Header header;
  uint64_t timebase = 0;
  uint32_t point_num = 0;
  uint8_t lidar_id = 0;
  boost::array<uint8_t, 3> rsvd{{0, 0, 0}};
  std::vector<CustomPoint> points;
};

}  // namespace livox_wire

namespace ros {
namespace message_traits {

template <>
struct IsMessage<livox_wire::CustomMsg> : TrueType {};
template <>
struct IsMessage<const livox_wire::CustomMsg> : TrueType {};
template <>
struct HasHeader<livox_wire::CustomMsg> : TrueType {};
template <>
struct HasHeader<const livox_wire::CustomMsg> : TrueType {};

template <>
struct MD5Sum<livox_wire::CustomMsg> {
  static const char* value() { return "e4d6829bdfe657cb6c21a746c86b21a6"; }
  static const char* value(const livox_wire::CustomMsg&) { return value(); }
};

template <>
struct DataType<livox_wire::CustomMsg> {
  static const char* value() { return "livox_ros_driver/CustomMsg"; }
  static const char* value(const livox_wire::CustomMsg&) { return value(); }
};

template <>
struct Definition<livox_wire::CustomMsg> {
  static const char* value() {
    return "Header header\nuint64 timebase\nuint32 point_num\nuint8 lidar_id\n"
           "uint8[3] rsvd\nlivox_ros_driver/CustomPoint[] points\n";
  }
  static const char* value(const livox_wire::CustomMsg&) { return value(); }
};

}  // namespace message_traits

namespace serialization {

template <>
struct Serializer<livox_wire::CustomPoint> {
  template <typename Stream, typename T>
  inline static void allInOne(Stream& stream, T value) {
    stream.next(value.offset_time);
    stream.next(value.x);
    stream.next(value.y);
    stream.next(value.z);
    stream.next(value.reflectivity);
    stream.next(value.tag);
    stream.next(value.line);
  }
  ROS_DECLARE_ALLINONE_SERIALIZER;
};

template <>
struct Serializer<livox_wire::CustomMsg> {
  template <typename Stream, typename T>
  inline static void allInOne(Stream& stream, T value) {
    stream.next(value.header);
    stream.next(value.timebase);
    stream.next(value.point_num);
    stream.next(value.lidar_id);
    stream.next(value.rsvd);
    stream.next(value.points);
  }
  ROS_DECLARE_ALLINONE_SERIALIZER;
};

}  // namespace serialization
}  // namespace ros

struct ProjectionFrame {
  std::vector<cv::Point2f> image_points;
  std::vector<double> camera_depths;
};

class PixelToLidarPointNode {
 public:
  PixelToLidarPointNode() : nh_(), pnh_("~") {
    loadParameters();

    if (!loadCalibration()) {
      ROS_FATAL("[pixel_to_lidar_point] failed to load calibration files");
      ros::shutdown();
      return;
    }

    pixel_sub_ = nh_.subscribe(pixel_topic_, 10, &PixelToLidarPointNode::pixelCallback, this);
    projection_pixel_topic_ = projection_image_topic_ + "_mouse_left";
    if (projection_pixel_topic_ != pixel_topic_) {
      projection_pixel_sub_ =
          nh_.subscribe(projection_pixel_topic_, 10, &PixelToLidarPointNode::pixelCallback, this);
    }
    image_sub_ = nh_.subscribe(image_topic_, sync_subscriber_queue_size_,
                               &PixelToLidarPointNode::imageCallback, this);
    discoverPointCloudType(ros::TimerEvent());
    if (!point_cloud_sub_) {
      point_cloud_discovery_timer_ =
          nh_.createTimer(ros::Duration(1.0), &PixelToLidarPointNode::discoverPointCloudType, this);
    }
    image_point_pub_ = nh_.advertise<geometry_msgs::PointStamped>(output_topic_, 10);
    projection_image_pub_ =
        nh_.advertise<sensor_msgs::Image>(projection_image_topic_, 1);

    ROS_INFO("[pixel_to_lidar_point] pixel_topic=%s image_topic=%s point_cloud_topic=%s output_topic=%s",
             pixel_topic_.c_str(), image_topic_.c_str(), point_cloud_topic_.c_str(),
             output_topic_.c_str());
    ROS_INFO("[pixel_to_lidar_point] projection image mouse topic=%s",
             projection_pixel_topic_.c_str());
    ROS_INFO("[pixel_to_lidar_point] calibration image=%dx%d lidar_frame=%s sync_slop=%.3fs",
             calibration_image_width_, calibration_image_height_, output_frame_id_.c_str(),
             sync_slop_sec_);
    ROS_INFO("[pixel_to_lidar_point] intrinsic_file=%s", intrinsic_file_.c_str());
    ROS_INFO("[pixel_to_lidar_point] extrinsic_file=%s", extrinsic_file_.c_str());
    ROS_INFO("[pixel_to_lidar_point] projection_image_topic=%s depth_range=[%.2f, %.2f] m "
             "accumulation=%d frame(s)",
             projection_image_topic_.c_str(), visualization_min_depth_,
             visualization_max_depth_, projection_accumulation_frames_);
  }

 private:
  void loadParameters() {
    pnh_.param<std::string>("pixel_topic", pixel_topic_,
                            std::string("/cam_detection/image_raw_mouse_left"));
    pnh_.param<std::string>("image_topic", image_topic_,
                            std::string("/cam_detection/image_raw"));
    pnh_.param<std::string>("output_topic", output_topic_, std::string("/image_point"));
    pnh_.param<std::string>("projection_image_topic", projection_image_topic_,
                            std::string("/cam_detection/lidar_projection_image"));
    pnh_.param<std::string>("output_frame_id", output_frame_id_, std::string("livox_frame"));
    pnh_.param<std::string>("intrinsic_file", intrinsic_file_,
                            std::string("/home/nv/ROS1/ifc_plus/data/parameters/intrinsic.txt"));
    pnh_.param<std::string>("extrinsic_file", extrinsic_file_,
                            std::string("/home/nv/ROS1/ifc_plus/data/parameters/extrinsic.txt"));
    pnh_.param<std::string>("point_cloud_topic", point_cloud_topic_, std::string("/livox/lidar"));
    pnh_.param<int>("calibration_image_width", calibration_image_width_, 2448);
    pnh_.param<int>("calibration_image_height", calibration_image_height_, 2048);
    pnh_.param<int>("sync_subscriber_queue_size", sync_subscriber_queue_size_, 5);
    pnh_.param<double>("sync_slop_sec", sync_slop_sec_, 0.05);
    pnh_.param<double>("visualization_min_depth", visualization_min_depth_, 0.5);
    pnh_.param<double>("visualization_max_depth", visualization_max_depth_, 30.0);
    pnh_.param<int>("visualization_point_radius", visualization_point_radius_, 2);
    pnh_.param<int>("projection_accumulation_frames", projection_accumulation_frames_, 10);

    sync_subscriber_queue_size_ = std::max(1, sync_subscriber_queue_size_);
    sync_slop_sec_ = std::max(0.0, sync_slop_sec_);
    visualization_point_radius_ = std::max(1, visualization_point_radius_);
    projection_accumulation_frames_ =
        std::max(1, std::min(max_projection_accumulation_frames_,
                             projection_accumulation_frames_));
  }

  static std::string normalizedFrameId(const std::string& frame_id) {
    if (!frame_id.empty() && frame_id.front() == '/') {
      return frame_id.substr(1);
    }
    return frame_id;
  }

  static bool parseNumericLine(const std::string& line, std::vector<double>* values) {
    values->clear();
    std::istringstream iss(line);
    double v = 0.0;
    while (iss >> v) {
      values->push_back(v);
    }
    return !values->empty();
  }

  static std::string trim(const std::string& s) {
    std::size_t first = 0;
    while (first < s.size() && std::isspace(static_cast<unsigned char>(s[first]))) {
      ++first;
    }
    std::size_t last = s.size();
    while (last > first && std::isspace(static_cast<unsigned char>(s[last - 1]))) {
      --last;
    }
    return s.substr(first, last - first);
  }

  static bool readNumericRow(std::ifstream& fin, std::size_t min_values,
                             std::vector<double>* values) {
    values->clear();

    std::string line;
    while (std::getline(fin, line)) {
      const std::string t = trim(line);
      if (t.empty()) {
        continue;
      }
      if (!parseNumericLine(t, values)) {
        continue;
      }
      if (values->size() < min_values) {
        values->clear();
        continue;
      }
      return true;
    }

    return false;
  }

  bool loadIntrinsicFile() {
    std::ifstream fin(intrinsic_file_);
    if (!fin.is_open()) {
      ROS_ERROR("[pixel_to_lidar_point] cannot open intrinsic file: %s", intrinsic_file_.c_str());
      return false;
    }

    std::vector<double> row;
    std::vector<double> intrinsic_values;
    intrinsic_values.reserve(9);
    for (int i = 0; i < 3; ++i) {
      if (!readNumericRow(fin, 3, &row)) {
        ROS_ERROR("[pixel_to_lidar_point] intrinsic file format mismatch: %s",
                  intrinsic_file_.c_str());
        return false;
      }
      intrinsic_values.insert(intrinsic_values.end(), row.begin(), row.begin() + 3);
    }

    std::vector<double> distortion_values;
    if (!readNumericRow(fin, 5, &distortion_values)) {
      ROS_ERROR("[pixel_to_lidar_point] distortion coefficients missing in: %s",
                intrinsic_file_.c_str());
      return false;
    }

    camera_matrix_ = cv::Mat::eye(3, 3, CV_64F);
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        camera_matrix_.at<double>(r, c) = intrinsic_values[static_cast<std::size_t>(r * 3 + c)];
      }
    }

    distortion_coeffs_ = cv::Mat::zeros(5, 1, CV_64F);
    for (int i = 0; i < 5; ++i) {
      distortion_coeffs_.at<double>(i, 0) = distortion_values[static_cast<std::size_t>(i)];
    }

    return true;
  }

  bool loadExtrinsicFile() {
    std::ifstream fin(extrinsic_file_);
    if (!fin.is_open()) {
      ROS_ERROR("[pixel_to_lidar_point] cannot open extrinsic file: %s", extrinsic_file_.c_str());
      return false;
    }

    extrinsic_lidar_to_cam_ = cv::Mat::eye(4, 4, CV_64F);
    std::vector<double> row;
    for (int r = 0; r < 3; ++r) {
      if (!readNumericRow(fin, 4, &row)) {
        ROS_ERROR("[pixel_to_lidar_point] extrinsic file format mismatch: %s",
                  extrinsic_file_.c_str());
        return false;
      }
      for (int c = 0; c < 4; ++c) {
        extrinsic_lidar_to_cam_.at<double>(r, c) = row[static_cast<std::size_t>(c)];
      }
    }

    return true;
  }

  bool loadCalibration() {
    if (!loadIntrinsicFile()) {
      return false;
    }
    if (!loadExtrinsicFile()) {
      return false;
    }

    const double fx = camera_matrix_.at<double>(0, 0);
    const double fy = camera_matrix_.at<double>(1, 1);
    if (std::abs(fx) < 1e-9 || std::abs(fy) < 1e-9) {
      ROS_ERROR("[pixel_to_lidar_point] invalid camera matrix, fx/fy too small");
      return false;
    }

    if (calibration_image_width_ <= 0 || calibration_image_height_ <= 0) {
      ROS_ERROR("[pixel_to_lidar_point] calibration image width/height must be positive");
      return false;
    }

    if (!std::isfinite(visualization_min_depth_) ||
        !std::isfinite(visualization_max_depth_) ||
        visualization_max_depth_ <= visualization_min_depth_) {
      ROS_ERROR("[pixel_to_lidar_point] visualization depth range is invalid");
      return false;
    }

    if (normalizedFrameId(output_frame_id_).empty()) {
      ROS_ERROR("[pixel_to_lidar_point] output_frame_id must name the lidar frame used by calibration");
      return false;
    }

    if (!cv::checkRange(camera_matrix_) || !cv::checkRange(distortion_coeffs_) ||
        !cv::checkRange(extrinsic_lidar_to_cam_)) {
      ROS_ERROR("[pixel_to_lidar_point] calibration contains NaN or infinity");
      return false;
    }

    const double det = cv::determinant(extrinsic_lidar_to_cam_(cv::Rect(0, 0, 3, 3)));
    if (std::abs(det) < 1e-9) {
      ROS_ERROR("[pixel_to_lidar_point] invalid extrinsic rotation, determinant too small");
      return false;
    }

    return true;
  }

  void depthColor(double depth, uint8_t* blue, uint8_t* green, uint8_t* red) const {
    const double normalized = std::max(
        0.0, std::min(1.0, (depth - visualization_min_depth_) /
                               (visualization_max_depth_ - visualization_min_depth_)));
    // Near points are red, middle-distance points green, and far points blue.
    *red = static_cast<uint8_t>(255.0 * std::max(0.0, 1.0 - 2.0 * normalized));
    *green = static_cast<uint8_t>(255.0 * (1.0 - std::abs(2.0 * normalized - 1.0)));
    *blue = static_cast<uint8_t>(255.0 * std::max(0.0, 2.0 * normalized - 1.0));
  }

  void updateProjectionAccumulationFrames() {
    int requested_frames = projection_accumulation_frames_;
    if (!pnh_.getParamCached("projection_accumulation_frames", requested_frames)) {
      requested_frames = 1;
    }
    requested_frames =
        std::max(1, std::min(max_projection_accumulation_frames_, requested_frames));
    if (requested_frames != projection_accumulation_frames_) {
      projection_accumulation_frames_ = requested_frames;
      ROS_INFO("[pixel_to_lidar_point] projection accumulation changed to %d frame(s)",
               projection_accumulation_frames_);
    }
    while (projection_history_.size() >
           static_cast<std::size_t>(projection_accumulation_frames_)) {
      projection_history_.pop_front();
    }
  }

  void publishProjectionImage(const sensor_msgs::ImageConstPtr& image_msg) {
    if (projection_image_pub_.getNumSubscribers() == 0) {
      return;
    }

    if (image_msg->encoding != sensor_msgs::image_encodings::BGR8 ||
        image_msg->step < image_msg->width * 3U ||
        image_msg->data.size() < static_cast<std::size_t>(image_msg->step) * image_msg->height) {
      ROS_ERROR_THROTTLE(2.0,
                         "[pixel_to_lidar_point] projection visualization requires a valid "
                         "bgr8 image; received encoding=%s",
                         image_msg->encoding.c_str());
      return;
    }

    sensor_msgs::Image output_image = *image_msg;
    for (const ProjectionFrame& frame : projection_history_) {
      for (std::size_t i = 0; i < frame.image_points.size(); ++i) {
        uint8_t blue = 0;
        uint8_t green = 0;
        uint8_t red = 0;
        depthColor(frame.camera_depths[i], &blue, &green, &red);
        const int center_x = static_cast<int>(std::lround(frame.image_points[i].x));
        const int center_y = static_cast<int>(std::lround(frame.image_points[i].y));
        for (int dy = -visualization_point_radius_; dy <= visualization_point_radius_; ++dy) {
          for (int dx = -visualization_point_radius_; dx <= visualization_point_radius_; ++dx) {
            if (dx * dx + dy * dy > visualization_point_radius_ * visualization_point_radius_) {
              continue;
            }
            const int pixel_x = center_x + dx;
            const int pixel_y = center_y + dy;
            if (pixel_x < 0 || pixel_y < 0 || pixel_x >= static_cast<int>(output_image.width) ||
                pixel_y >= static_cast<int>(output_image.height)) {
              continue;
            }
            const std::size_t offset = static_cast<std::size_t>(pixel_y) * output_image.step +
                                       static_cast<std::size_t>(pixel_x) * 3U;
            output_image.data[offset] = blue;
            output_image.data[offset + 1U] = green;
            output_image.data[offset + 2U] = red;
          }
        }
      }
    }

    projection_image_pub_.publish(output_image);
  }

  void discoverPointCloudType(const ros::TimerEvent&) {
    if (point_cloud_sub_) {
      point_cloud_discovery_timer_.stop();
      return;
    }

    ros::master::V_TopicInfo topics;
    if (!ros::master::getTopics(topics)) {
      ROS_WARN_THROTTLE(2.0, "[pixel_to_lidar_point] cannot query ROS master topics");
      return;
    }

    std::string data_type;
    for (const ros::master::TopicInfo& topic : topics) {
      if (topic.name == point_cloud_topic_) {
        data_type = topic.datatype;
        break;
      }
    }

    if (data_type.empty()) {
      ROS_WARN_THROTTLE(2.0, "[pixel_to_lidar_point] waiting for point cloud topic: %s",
                        point_cloud_topic_.c_str());
      return;
    }

    if (data_type == "sensor_msgs/PointCloud2") {
      point_cloud_sub_ = nh_.subscribe(point_cloud_topic_, sync_subscriber_queue_size_,
                                       &PixelToLidarPointNode::pointCloud2Callback, this);
    } else if (data_type == "livox_ros_driver/CustomMsg") {
      point_cloud_sub_ = nh_.subscribe(point_cloud_topic_, sync_subscriber_queue_size_,
                                       &PixelToLidarPointNode::livoxPointCloudCallback, this);
    } else {
      ROS_ERROR_THROTTLE(2.0,
                         "[pixel_to_lidar_point] unsupported point cloud type '%s' on %s",
                         data_type.c_str(), point_cloud_topic_.c_str());
      return;
    }

    point_cloud_data_type_ = data_type;
    point_cloud_discovery_timer_.stop();
    ROS_INFO("[pixel_to_lidar_point] subscribed to %s as %s", point_cloud_topic_.c_str(),
             point_cloud_data_type_.c_str());
  }

  void imageCallback(const sensor_msgs::ImageConstPtr& msg) {
    latest_image_ = msg;
    latest_image_receive_time_ = ros::Time::now();
  }

  bool getSynchronizedImage(const ros::Time& cloud_receive_time,
                            sensor_msgs::ImageConstPtr* image_msg) const {
    if (!latest_image_) {
      ROS_WARN_THROTTLE(2.0, "[pixel_to_lidar_point] waiting for camera image");
      return false;
    }

    const double receive_time_difference =
        std::abs((cloud_receive_time - latest_image_receive_time_).toSec());
    if (receive_time_difference > sync_slop_sec_) {
      ROS_WARN_THROTTLE(2.0,
                        "[pixel_to_lidar_point] image/cloud receive-time difference %.3fs "
                        "exceeds %.3fs",
                        receive_time_difference, sync_slop_sec_);
      return false;
    }

    *image_msg = latest_image_;
    return true;
  }

  void pointCloud2Callback(const sensor_msgs::PointCloud2ConstPtr& msg) {
    sensor_msgs::ImageConstPtr image_msg;
    if (!getSynchronizedImage(ros::Time::now(), &image_msg)) {
      return;
    }

    std::vector<cv::Point3f> points;
    points.reserve(msg->width * msg->height);
    try {
      sensor_msgs::PointCloud2ConstIterator<float> it_x(*msg, "x");
      sensor_msgs::PointCloud2ConstIterator<float> it_y(*msg, "y");
      sensor_msgs::PointCloud2ConstIterator<float> it_z(*msg, "z");
      for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
        points.emplace_back(*it_x, *it_y, *it_z);
      }
    } catch (const std::runtime_error& exception) {
      ROS_ERROR_THROTTLE(2.0, "[pixel_to_lidar_point] invalid PointCloud2 fields: %s",
                         exception.what());
      return;
    }

    processPointCloud(image_msg, msg->header.frame_id, points);
  }

  void livoxPointCloudCallback(const livox_wire::CustomMsg::ConstPtr& msg) {
    sensor_msgs::ImageConstPtr image_msg;
    if (!getSynchronizedImage(ros::Time::now(), &image_msg)) {
      return;
    }

    std::vector<cv::Point3f> points;
    points.reserve(msg->points.size());
    for (const livox_wire::CustomPoint& point : msg->points) {
      points.emplace_back(point.x, point.y, point.z);
    }

    processPointCloud(image_msg, msg->header.frame_id, points);
  }

  void processPointCloud(const sensor_msgs::ImageConstPtr& image_msg,
                         const std::string& cloud_frame_id,
                         const std::vector<cv::Point3f>& input_points) {
    if (static_cast<int>(image_msg->width) != calibration_image_width_ ||
        static_cast<int>(image_msg->height) != calibration_image_height_) {
      ROS_ERROR_THROTTLE(2.0,
                         "[pixel_to_lidar_point] image is %ux%u, but calibration is for %dx%d; "
                         "projection rejected",
                         image_msg->width, image_msg->height, calibration_image_width_,
                         calibration_image_height_);
      projected_lidar_points_.clear();
      projected_image_points_.clear();
      projection_history_.clear();
      have_synchronized_data_ = false;
      return;
    }

    if (normalizedFrameId(cloud_frame_id) != normalizedFrameId(output_frame_id_)) {
      ROS_ERROR_THROTTLE(2.0,
                         "[pixel_to_lidar_point] cloud frame '%s' differs from calibrated lidar "
                         "frame '%s'; projection rejected",
                         cloud_frame_id.c_str(), output_frame_id_.c_str());
      projected_lidar_points_.clear();
      projected_image_points_.clear();
      projection_history_.clear();
      have_synchronized_data_ = false;
      return;
    }

    std::vector<cv::Point3d> lidar_points;
    std::vector<cv::Point2f> image_points;
    std::vector<double> camera_depths;
    lidar_points.reserve(input_points.size());
    image_points.reserve(input_points.size());
    camera_depths.reserve(input_points.size());

    const double r00 = extrinsic_lidar_to_cam_.at<double>(0, 0);
    const double r01 = extrinsic_lidar_to_cam_.at<double>(0, 1);
    const double r02 = extrinsic_lidar_to_cam_.at<double>(0, 2);
    const double tx = extrinsic_lidar_to_cam_.at<double>(0, 3);
    const double r10 = extrinsic_lidar_to_cam_.at<double>(1, 0);
    const double r11 = extrinsic_lidar_to_cam_.at<double>(1, 1);
    const double r12 = extrinsic_lidar_to_cam_.at<double>(1, 2);
    const double ty = extrinsic_lidar_to_cam_.at<double>(1, 3);
    const double r20 = extrinsic_lidar_to_cam_.at<double>(2, 0);
    const double r21 = extrinsic_lidar_to_cam_.at<double>(2, 1);
    const double r22 = extrinsic_lidar_to_cam_.at<double>(2, 2);
    const double tz = extrinsic_lidar_to_cam_.at<double>(2, 3);

    for (const cv::Point3f& point : input_points) {
      const float x = point.x;
      const float y = point.y;
      const float z = point.z;

      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }

      if (std::abs(x) < 1e-9 && std::abs(y) < 1e-9 && std::abs(z) < 1e-9) {
        continue;
      }

      const double cx_cam = r00 * x + r01 * y + r02 * z + tx;
      const double cy_cam = r10 * x + r11 * y + r12 * z + ty;
      const double cz_cam = r20 * x + r21 * y + r22 * z + tz;

      if (cz_cam <= 1e-9) {
        continue;
      }

      const double xn = cx_cam / cz_cam;
      const double yn = cy_cam / cz_cam;

      // Brown-Conrady distortion. Project into the raw (distorted) image so that the
      // projected point and the mouse coordinate use exactly the same pixel plane.
      const double k1 = distortion_coeffs_.at<double>(0, 0);
      const double k2 = distortion_coeffs_.at<double>(1, 0);
      const double p1 = distortion_coeffs_.at<double>(2, 0);
      const double p2 = distortion_coeffs_.at<double>(3, 0);
      const double k3 = distortion_coeffs_.at<double>(4, 0);
      const double r2 = xn * xn + yn * yn;
      const double radial = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2;
      const double xd = xn * radial + 2.0 * p1 * xn * yn + p2 * (r2 + 2.0 * xn * xn);
      const double yd = yn * radial + p1 * (r2 + 2.0 * yn * yn) + 2.0 * p2 * xn * yn;

      const double pixel_h_x = camera_matrix_.at<double>(0, 0) * xd +
                               camera_matrix_.at<double>(0, 1) * yd +
                               camera_matrix_.at<double>(0, 2);
      const double pixel_h_y = camera_matrix_.at<double>(1, 0) * xd +
                               camera_matrix_.at<double>(1, 1) * yd +
                               camera_matrix_.at<double>(1, 2);
      const double pixel_h_w = camera_matrix_.at<double>(2, 0) * xd +
                               camera_matrix_.at<double>(2, 1) * yd +
                               camera_matrix_.at<double>(2, 2);
      if (!std::isfinite(pixel_h_w) || std::abs(pixel_h_w) < 1e-12) {
        continue;
      }
      const double u = pixel_h_x / pixel_h_w;
      const double v = pixel_h_y / pixel_h_w;

      if (!std::isfinite(u) || !std::isfinite(v) || u < 0.0 || v < 0.0 ||
          u >= static_cast<double>(image_msg->width) ||
          v >= static_cast<double>(image_msg->height)) {
        continue;
      }

      lidar_points.emplace_back(x, y, z);
      image_points.emplace_back(static_cast<float>(u), static_cast<float>(v));
      camera_depths.emplace_back(cz_cam);
    }

    updateProjectionAccumulationFrames();
    ProjectionFrame projection_frame;
    projection_frame.image_points = image_points;
    projection_frame.camera_depths = camera_depths;
    projection_history_.push_back(std::move(projection_frame));
    while (projection_history_.size() >
           static_cast<std::size_t>(projection_accumulation_frames_)) {
      projection_history_.pop_front();
    }
    publishProjectionImage(image_msg);

    projected_lidar_points_.swap(lidar_points);
    projected_image_points_.swap(image_points);
    synchronized_cloud_header_.stamp = image_msg->header.stamp;
    synchronized_cloud_header_.frame_id = cloud_frame_id;
    have_synchronized_data_ = true;

    if (projected_lidar_points_.empty()) {
      ROS_WARN_THROTTLE(5.0, "[pixel_to_lidar_point] no valid lidar points projected into image plane");
    }
  }

  void pixelCallback(const geometry_msgs::PointConstPtr& msg) {
    if (!have_synchronized_data_ || projected_lidar_points_.empty() ||
        projected_image_points_.empty()) {
      ROS_WARN_THROTTLE(2.0, "[pixel_to_lidar_point] no synchronized projected data available");
      return;
    }

    if (!std::isfinite(msg->x) || !std::isfinite(msg->y) || msg->x < 0.0 || msg->y < 0.0 ||
        msg->x >= calibration_image_width_ || msg->y >= calibration_image_height_) {
      ROS_WARN_THROTTLE(2.0, "[pixel_to_lidar_point] clicked pixel is outside the image");
      return;
    }

    double best_dist_sq = std::numeric_limits<double>::infinity();
    std::size_t best_index = 0;

    for (std::size_t i = 0; i < projected_image_points_.size(); ++i) {
      const double dx = projected_image_points_[i].x - msg->x;
      const double dy = projected_image_points_[i].y - msg->y;
      const double dist_sq = dx * dx + dy * dy;
      if (dist_sq < best_dist_sq) {
        best_dist_sq = dist_sq;
        best_index = i;
      }
    }

    geometry_msgs::PointStamped out;
    out.header = synchronized_cloud_header_;
    out.point.x = projected_lidar_points_[best_index].x;
    out.point.y = projected_lidar_points_[best_index].y;
    out.point.z = projected_lidar_points_[best_index].z;

    image_point_pub_.publish(out);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber pixel_sub_;
  ros::Subscriber projection_pixel_sub_;
  ros::Subscriber image_sub_;
  ros::Subscriber point_cloud_sub_;
  ros::Publisher image_point_pub_;
  ros::Publisher projection_image_pub_;
  ros::Timer point_cloud_discovery_timer_;

  std::string pixel_topic_;
  std::string projection_pixel_topic_;
  std::string image_topic_;
  std::string output_topic_;
  std::string projection_image_topic_;
  std::string output_frame_id_;
  std::string intrinsic_file_;
  std::string extrinsic_file_;
  std::string point_cloud_topic_;
  std::string point_cloud_data_type_;
  int calibration_image_width_ = 0;
  int calibration_image_height_ = 0;
  int sync_subscriber_queue_size_ = 5;
  double sync_slop_sec_ = 0.05;
  double visualization_min_depth_ = 0.5;
  double visualization_max_depth_ = 30.0;
  int visualization_point_radius_ = 2;
  static constexpr int max_projection_accumulation_frames_ = 100;
  int projection_accumulation_frames_ = 1;

  cv::Mat camera_matrix_;
  cv::Mat distortion_coeffs_;
  cv::Mat extrinsic_lidar_to_cam_;
  std::vector<cv::Point3d> projected_lidar_points_;
  std::vector<cv::Point2f> projected_image_points_;
  std::deque<ProjectionFrame> projection_history_;
  sensor_msgs::ImageConstPtr latest_image_;
  ros::Time latest_image_receive_time_;
  std_msgs::Header synchronized_cloud_header_;
  bool have_synchronized_data_ = false;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "pixel_to_lidar_point_node");
  PixelToLidarPointNode node;
  ros::spin();
  return 0;
}
