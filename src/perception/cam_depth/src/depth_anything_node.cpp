#include <algorithm>
#include <cmath>
#include <exception>
#include <stdexcept>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/opencv.hpp>
#include <ros/ros.h>
#include <sensor_msgs/Image.h>

class DepthAnythingNode {
 public:
  DepthAnythingNode() : nh_(), pnh_("~"), image_transport_(nh_) {
    loadParameters();

    cv::setNumThreads(inference_threads_);
    net_ = cv::dnn::readNetFromONNX(model_path_);
    net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
    net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);

    image_subscriber_ = image_transport_.subscribe(
        image_topic_, 1, &DepthAnythingNode::imageCallback, this);
    depth_publisher_ = image_transport_.advertise(depth_topic_, 1);
    depth_visualization_publisher_ =
        image_transport_.advertise(depth_visualization_topic_, 1);

    ROS_INFO("cam_depth configured: image=%s depth=%s visualization=%s model=%s input=%dx%d",
             image_topic_.c_str(), depth_topic_.c_str(),
             depth_visualization_topic_.c_str(), model_path_.c_str(), input_width_,
             input_height_);
  }

 private:
  void loadParameters() {
    pnh_.param<std::string>("image_topic", image_topic_, "/cam_detection/image_raw");
    pnh_.param<std::string>("depth_topic", depth_topic_, "/cam_depth/depth");
    pnh_.param<std::string>("depth_visualization_topic", depth_visualization_topic_,
                            "/cam_depth/depth_visualization");
    pnh_.param<std::string>("model_path", model_path_, "");
    pnh_.param<int>("input_width", input_width_, 518);
    pnh_.param<int>("input_height", input_height_, 518);
    pnh_.param<int>("inference_threads", inference_threads_, 1);
    pnh_.param<float>("max_depth_m", max_depth_m_, 80.0F);

    if (model_path_.empty()) {
      throw std::runtime_error("The private parameter '~model_path' is required");
    }
    if (input_width_ <= 0 || input_height_ <= 0 || inference_threads_ <= 0 ||
        max_depth_m_ <= 0.0F) {
      throw std::runtime_error("input dimensions, inference_threads and max_depth_m must be positive");
    }
  }

  void imageCallback(const sensor_msgs::ImageConstPtr& message) {
    try {
      const cv::Mat image = cv_bridge::toCvShare(message, "bgr8")->image;
      if (image.empty()) {
        ROS_WARN_THROTTLE(2.0, "Received an empty image");
        return;
      }

      cv::Mat depth = infer(image);
      const std_msgs::Header header = message->header;
      depth_publisher_.publish(cv_bridge::CvImage(header, "32FC1", depth).toImageMsg());

      cv::Mat visualization;
      depth.convertTo(visualization, CV_8UC1, 255.0 / max_depth_m_);
      depth_visualization_publisher_.publish(
          cv_bridge::CvImage(header, "mono8", visualization).toImageMsg());
    } catch (const cv_bridge::Exception& exception) {
      ROS_ERROR_THROTTLE(2.0, "Cannot convert input image: %s", exception.what());
    } catch (const std::exception& exception) {
      ROS_ERROR_THROTTLE(2.0, "Depth inference failed: %s", exception.what());
    }
  }

  cv::Mat infer(const cv::Mat& image) {
    cv::Mat rgb;
    cv::cvtColor(image, rgb, cv::COLOR_BGR2RGB);
    cv::Mat blob = cv::dnn::blobFromImage(
        rgb, 1.0 / 255.0, cv::Size(input_width_, input_height_),
        cv::Scalar(0.485, 0.456, 0.406), true, false, CV_32F);
    const float standard_deviations[] = {0.229F, 0.224F, 0.225F};
    for (int channel = 0; channel < 3; ++channel) {
      float* channel_data = blob.ptr<float>(0, channel);
      const int channel_size = input_width_ * input_height_;
      for (int index = 0; index < channel_size; ++index) {
        channel_data[index] /= standard_deviations[channel];
      }
    }

    net_.setInput(blob);
    const cv::Mat output = net_.forward();
    const std::size_t expected_values =
        static_cast<std::size_t>(input_width_) * input_height_;
    if (output.empty() || output.total() < expected_values) {
      throw std::runtime_error("Depth model output is empty or smaller than the configured input size");
    }

    cv::Mat model_depth(input_height_, input_width_, CV_32FC1);
    const cv::Mat flattened = output.reshape(1, 1);
    std::copy(flattened.ptr<float>(), flattened.ptr<float>() + expected_values,
              model_depth.ptr<float>());

    cv::Mat depth;
    cv::resize(model_depth, depth, image.size(), 0.0, 0.0, cv::INTER_CUBIC);
    cv::max(depth, 0.0F, depth);
    return depth;
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  image_transport::ImageTransport image_transport_;
  image_transport::Subscriber image_subscriber_;
  image_transport::Publisher depth_publisher_;
  image_transport::Publisher depth_visualization_publisher_;
  cv::dnn::Net net_;

  std::string image_topic_;
  std::string depth_topic_;
  std::string depth_visualization_topic_;
  std::string model_path_;
  int input_width_ = 518;
  int input_height_ = 518;
  int inference_threads_ = 1;
  float max_depth_m_ = 80.0F;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "depth_anything_node");
  try {
    DepthAnythingNode node;
    ros::spin();
  } catch (const std::exception& exception) {
    ROS_FATAL("Failed to start cam_depth: %s", exception.what());
    return 1;
  }
  return 0;
}