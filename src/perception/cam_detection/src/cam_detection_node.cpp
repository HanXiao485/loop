#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include <camera_info_manager/camera_info_manager.h>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <opencv2/opencv.hpp>
#include <ros/ros.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>

class CamDetectionNode {
public:
  CamDetectionNode()
      : nh_(),
        pnh_("~"),
        it_(nh_),
        camera_info_manager_(nh_, "hikrobot_camera") {
    loadParameters();

    image_pub_ = it_.advertise(image_topic_, 1);
    camera_info_pub_ = nh_.advertise<sensor_msgs::CameraInfo>(camera_info_topic_, 1);

    if (!camera_info_url_.empty()) {
      if (!camera_info_manager_.validateURL(camera_info_url_)) {
        ROS_WARN_STREAM("camera_info_url is invalid: " << camera_info_url_);
      } else if (!camera_info_manager_.loadCameraInfo(camera_info_url_)) {
        ROS_WARN_STREAM("Failed to load camera_info_url: " << camera_info_url_);
      }
    }

    ROS_INFO_STREAM("cam_detection node configured");
    ROS_INFO_STREAM("stream_url: " << stream_url_);
    ROS_INFO_STREAM("image_topic: " << image_topic_);
    ROS_INFO_STREAM("camera_info_topic: " << camera_info_topic_);
    ROS_INFO_STREAM("frame_id: " << frame_id_);
  }

  void run() {
    ros::Rate loop_rate(loop_rate_hz_);

    while (ros::ok()) {
      if (!capture_.isOpened()) {
        tryOpenStream();
      }

      if (capture_.isOpened()) {
        cv::Mat frame;
        if (capture_.read(frame) && !frame.empty()) {
          publishFrame(frame);
        } else {
          ROS_WARN_THROTTLE(2.0, "Failed to read frame, reconnecting RTSP stream...");
          capture_.release();
        }
      }

      ros::spinOnce();
      loop_rate.sleep();
    }

    capture_.release();
  }

private:
  void loadParameters() {
    pnh_.param<std::string>("image_topic", image_topic_, "/cam_detection/image_raw");
    pnh_.param<std::string>("camera_info_topic", camera_info_topic_, "/cam_detection/camera_info");
    pnh_.param<std::string>("frame_id", frame_id_, "camera_link");
    pnh_.param<std::string>("camera_name", camera_name_, "hikrobot_camera");
    pnh_.param<std::string>("camera_info_url", camera_info_url_, "");

    std::string ip;
    std::string username;
    std::string password;
    std::string stream_path;
    int port = 554;
    pnh_.param<std::string>("ip", ip, "192.168.144.9");
    pnh_.param<std::string>("username", username, "admin");
    pnh_.param<std::string>("password", password, "admin");
    pnh_.param<int>("port", port, 554);
    pnh_.param<std::string>("stream_path", stream_path, "/Streaming/Channels/101");

    pnh_.param<std::string>("stream_url", stream_url_, "");
    if (stream_url_.empty()) {
      stream_url_ = "rtsp://" + username + ":" + password + "@" + ip + ":" +
                    std::to_string(port) + stream_path;
    }

    pnh_.param<double>("loop_rate_hz", loop_rate_hz_, 30.0);
    pnh_.param<int>("desired_width", desired_width_, 0);
    pnh_.param<int>("desired_height", desired_height_, 0);
    pnh_.param<double>("desired_fps", desired_fps_, 0.0);
    pnh_.param<int>("reconnect_delay_ms", reconnect_delay_ms_, 1000);

    camera_info_manager_.setCameraName(camera_name_);
  }

  void tryOpenStream() {
    ROS_INFO_THROTTLE(5.0, "Opening RTSP stream...");

    capture_.open(stream_url_, cv::CAP_FFMPEG);
    if (!capture_.isOpened()) {
      capture_.open(stream_url_);
    }

    if (!capture_.isOpened()) {
      ROS_WARN_THROTTLE(2.0, "Cannot open RTSP stream. Check IP/auth/path.");
      std::this_thread::sleep_for(std::chrono::milliseconds(reconnect_delay_ms_));
      return;
    }

    if (desired_width_ > 0) {
      capture_.set(cv::CAP_PROP_FRAME_WIDTH, desired_width_);
    }
    if (desired_height_ > 0) {
      capture_.set(cv::CAP_PROP_FRAME_HEIGHT, desired_height_);
    }
    if (desired_fps_ > 0.0) {
      capture_.set(cv::CAP_PROP_FPS, desired_fps_);
    }

    ROS_INFO("RTSP stream opened successfully.");
  }

  void publishFrame(const cv::Mat &frame) {
    std_msgs::Header header;
    header.stamp = ros::Time::now();
    header.frame_id = frame_id_;

    const sensor_msgs::ImagePtr image_msg =
        cv_bridge::CvImage(header, "bgr8", frame).toImageMsg();

    sensor_msgs::CameraInfo camera_info_msg = camera_info_manager_.getCameraInfo();
    camera_info_msg.header = header;

    image_pub_.publish(image_msg);
    camera_info_pub_.publish(camera_info_msg);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  image_transport::ImageTransport it_;
  image_transport::Publisher image_pub_;
  ros::Publisher camera_info_pub_;

  camera_info_manager::CameraInfoManager camera_info_manager_;
  cv::VideoCapture capture_;

  std::string image_topic_;
  std::string camera_info_topic_;
  std::string frame_id_;
  std::string camera_name_;
  std::string camera_info_url_;
  std::string stream_url_;

  double loop_rate_hz_ = 30.0;
  int desired_width_ = 0;
  int desired_height_ = 0;
  double desired_fps_ = 0.0;
  int reconnect_delay_ms_ = 1000;
};

int main(int argc, char **argv) {
  ros::init(argc, argv, "cam_detection_node");

  CamDetectionNode node;
  node.run();
  return 0;
}
