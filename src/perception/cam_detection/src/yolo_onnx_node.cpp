#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <map>
#include <stdexcept>
#include <sstream>
#include <string>
#include <vector>

#include <image_transport/image_transport.h>
#include <opencv2/dnn.hpp>
#include <opencv2/core/ocl.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/opencv.hpp>
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <std_msgs/String.h>

#include "opencv_dnn_compat.hpp"
#ifdef CAM_DETECTION_TENSORRT
#include "tensorrt_backend.hpp"
#endif

struct Detection {
  int class_id = -1;
  float confidence = 0.0F;
  cv::Rect box;
};

class YoloOnnxNode {
 public:
  YoloOnnxNode() : nh_(), pnh_("~"), image_transport_(nh_) {
    if (!loadParameters()) {
      return;
    }

    try {
      cv::setNumThreads(inference_threads_);
      cv::ocl::setUseOpenCL(false);
      if (use_cuda_) {
#ifdef CAM_DETECTION_TENSORRT
        cuda_backend_.reset(new TensorRtBackend(model_path_, engine_path_, input_height_, input_width_));
#else
        throw std::runtime_error("use_cuda=true requires rebuilding cam_detection with CUDA and TensorRT SDKs");
#endif
      } else {
        net_ = cv::dnn::readNetFromONNX(model_path_);
        const int fixed = fixOnnxSpatialScale(net_, input_height_, input_width_);
        if (fixed > 0) {
          ROS_INFO("Applied OpenCV %s ONNX broadcast compatibility fix to %d Scale layer(s)",
                   CV_VERSION, fixed);
        }
        net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
        net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
        ROS_INFO("Inference backend: OpenCV CPU (use_cuda=false)");
      }
    } catch (const std::exception& exception) {
      ROS_FATAL("Failed to initialize YOLO inference: %s", exception.what());
      ros::shutdown();
      throw;
    }

    image_sub_ = image_transport_.subscribe(image_topic_, 1, &YoloOnnxNode::imageCallback, this);
    detection_pub_ = nh_.advertise<std_msgs::String>(detection_topic_, 1);
    annotated_pub_ = image_transport_.advertise(annotated_image_topic_, 1);

    ROS_INFO("yolo_onnx_node configured: image_topic=%s model=%s input=%dx%d OpenCV=%s threads=%d",
         image_topic_.c_str(), model_path_.c_str(), input_width_, input_height_,
         CV_VERSION, inference_threads_);
    ROS_INFO("yolo_onnx_node outputs: detections=%s annotated_image=%s",
             detection_topic_.c_str(), annotated_image_topic_.c_str());
  }

 private:
  bool loadParameters() {
    pnh_.param<std::string>("image_topic", image_topic_, "/cam_detection/image_raw");
    pnh_.param<std::string>("detection_topic", detection_topic_, "/cam_detection/detections");
    pnh_.param<std::string>("annotated_image_topic", annotated_image_topic_,
                            "/cam_detection/detection_image");
    pnh_.param<std::string>("model_path", model_path_, "");
    pnh_.param<std::string>("engine_path", engine_path_, "");
    pnh_.param<std::string>("class_names_path", class_names_path_, "");
    pnh_.param<std::string>("output_format", output_format_, "yolov8");
    pnh_.param<std::string>("output_layout", output_layout_,
                output_format_ == "yolov8" ? "bcn" : "bnc");
    pnh_.param<int>("input_width", input_width_, 640);
    pnh_.param<int>("input_height", input_height_, 640);
    pnh_.param<int>("inference_threads", inference_threads_, 1);
    pnh_.param<float>("confidence_threshold", confidence_threshold_, 0.25F);
    pnh_.param<float>("nms_threshold", nms_threshold_, 0.45F);
    pnh_.param<bool>("use_cuda", use_cuda_, true);

    if (model_path_.empty()) {
      ROS_FATAL("The private parameter '~model_path' is required.");
      ros::shutdown();
      return false;
    }
    if (use_cuda_ && engine_path_.empty()) {
      engine_path_ = model_path_ + ".engine";
    }
    if ((output_format_ != "yolov5" && output_format_ != "yolov8" && output_format_ != "nms") ||
        (output_layout_ != "bnc" && output_layout_ != "bcn") ||
        input_width_ <= 0 || input_height_ <= 0 || inference_threads_ <= 0) {
      ROS_FATAL("Invalid output_format, output_layout, or input dimensions.");
      ros::shutdown();
      return false;
    }
    input_width_ = std::max(1, input_width_);
    input_height_ = std::max(1, input_height_);
    confidence_threshold_ = std::max(0.0F, std::min(1.0F, confidence_threshold_));
    nms_threshold_ = std::max(0.0F, std::min(1.0F, nms_threshold_));
    loadClassNames();
    return true;
  }

  void loadClassNames() {
    if (class_names_path_.empty()) {
      return;
    }
    std::ifstream file(class_names_path_);
    if (!file.is_open()) {
      ROS_WARN("Cannot open class_names_path: %s", class_names_path_.c_str());
      return;
    }
    std::string name;
    while (std::getline(file, name)) {
      if (!name.empty() && name.back() == '\r') {
        name.pop_back();
      }
      class_names_.push_back(name);
    }
  }

  static cv::Mat letterbox(const cv::Mat& image, int width, int height, float* scale,
                           int* pad_x, int* pad_y) {
    *scale = std::min(static_cast<float>(width) / image.cols,
                      static_cast<float>(height) / image.rows);
    const int resized_width = std::max(1, static_cast<int>(std::round(image.cols * *scale)));
    const int resized_height = std::max(1, static_cast<int>(std::round(image.rows * *scale)));
    *pad_x = (width - resized_width) / 2;
    *pad_y = (height - resized_height) / 2;

    cv::Mat resized;
    cv::resize(image, resized, cv::Size(resized_width, resized_height));
    cv::Mat output(height, width, image.type(), cv::Scalar(114, 114, 114));
    resized.copyTo(output(cv::Rect(*pad_x, *pad_y, resized_width, resized_height)));
    return output;
  }

  std::vector<Detection> infer(const cv::Mat& image) {
    if (image.empty() || image.cols <= 0 || image.rows <= 0) {
      throw std::runtime_error("Received an empty image");
    }
    float scale = 1.0F;
    int pad_x = 0;
    int pad_y = 0;
    const cv::Mat input = letterbox(image, input_width_, input_height_, &scale, &pad_x, &pad_y);
    cv::Mat blob = cv::dnn::blobFromImage(input, 1.0 / 255.0, cv::Size(input_width_, input_height_),
                                          cv::Scalar(), true, false);
    std::vector<cv::Mat> outputs;
#ifdef CAM_DETECTION_TENSORRT
    if (cuda_backend_) {
      outputs.push_back(cuda_backend_->forward(blob));
    } else
#endif
    {
      net_.setInput(blob);
      net_.forward(outputs, net_.getUnconnectedOutLayersNames());
    }
    if (outputs.size() != 1) {
      throw std::runtime_error("Expected one detection output; multi-head/segmentation models are unsupported");
    }
    cv::Mat output = outputs.front();
    if (output.empty()) {
      return {};
    }
    if (output.type() != CV_32F || (output.dims != 2 && output.dims != 3) ||
        (output.dims == 3 && output.size[0] != 1)) {
      throw std::runtime_error("Expected float32 output [1,N,C], [1,C,N], or [N,C]");
    }
    const int rows = output.dims == 3 ? output.size[1] : output.rows;
    cv::Mat detections = output.reshape(1, rows);
    if (output_layout_ == "bcn") {
      detections = detections.t();
    }
    const int score_offset = output_format_ == "yolov5" ? 5 : 4;
    if ((output_format_ == "nms" && detections.cols != 6) ||
        (output_format_ != "nms" && detections.cols <= score_offset)) {
      throw std::runtime_error("Output shape does not match output_format/output_layout");
    }

    std::vector<cv::Rect> boxes;
    std::vector<float> scores;
    std::vector<int> class_ids;
    for (int row = 0; row < detections.rows; ++row) {
      const float* data = detections.ptr<float>(row);
      bool finite = true;
      for (int column = 0; column < detections.cols; ++column) {
        finite = finite && std::isfinite(data[column]);
      }
      if (!finite) {
        continue;
      }
      if (output_format_ == "nms") {
        const float confidence = data[4];
        if (confidence < confidence_threshold_) {
          continue;
        }
        if (data[5] < 0.0F || data[5] > 1000000.0F || std::floor(data[5]) != data[5]) {
          continue;
        }
        const int class_id = static_cast<int>(data[5]);
        const cv::Rect box = scaleBox(data[0], data[1], data[2], data[3], image.size(), scale,
                                      pad_x, pad_y, true);
        if (box.area() <= 0) {
          continue;
        }
        boxes.push_back(box);
        scores.push_back(confidence);
        class_ids.push_back(class_id);
        continue;
      }

      if (data[2] <= 0.0F || data[3] <= 0.0F) {
        continue;
      }
      const float objectness = output_format_ == "yolov5" ? data[4] : 1.0F;
      cv::Mat class_scores(1, detections.cols - score_offset, CV_32FC1,
                           const_cast<float*>(data + score_offset));
      cv::Point class_location;
      double class_score = 0.0;
      cv::minMaxLoc(class_scores, nullptr, &class_score, nullptr, &class_location);
      const float confidence = objectness * static_cast<float>(class_score);
      if (confidence < confidence_threshold_) {
        continue;
      }
      const cv::Rect box = scaleBox(data[0], data[1], data[2], data[3], image.size(), scale,
                                    pad_x, pad_y, false);
      if (box.area() <= 0) {
        continue;
      }
      boxes.push_back(box);
      scores.push_back(confidence);
      class_ids.push_back(class_location.x);
    }

    std::vector<Detection> result;
    std::map<int, std::vector<int>> class_indices;
    for (std::size_t index = 0; index < class_ids.size(); ++index) {
      class_indices[class_ids[index]].push_back(static_cast<int>(index));
    }
    for (const auto& entry : class_indices) {
      std::vector<cv::Rect> class_boxes;
      std::vector<float> class_scores;
      for (const int index : entry.second) {
        class_boxes.push_back(boxes[index]);
        class_scores.push_back(scores[index]);
      }
      std::vector<int> kept;
      cv::dnn::NMSBoxes(class_boxes, class_scores, confidence_threshold_, nms_threshold_, kept);
      for (const int local_index : kept) {
        const int index = entry.second[local_index];
        result.push_back({class_ids[index], scores[index], boxes[index]});
      }
    }
    return result;
  }

  static cv::Rect scaleBox(float x, float y, float width, float height, const cv::Size& image_size,
                           float scale, int pad_x, int pad_y, bool xyxy) {
    float left = xyxy ? x : x - width / 2.0F;
    float top = xyxy ? y : y - height / 2.0F;
    float right = xyxy ? width : x + width / 2.0F;
    float bottom = xyxy ? height : y + height / 2.0F;
    left = (left - pad_x) / scale;
    top = (top - pad_y) / scale;
    right = (right - pad_x) / scale;
    bottom = (bottom - pad_y) / scale;
    const int x0 = static_cast<int>(std::max(0.0F, std::min(static_cast<float>(image_size.width), left)));
    const int y0 = static_cast<int>(std::max(0.0F, std::min(static_cast<float>(image_size.height), top)));
    const int x1 = std::max(x0, static_cast<int>(std::max(0.0F, std::min(static_cast<float>(image_size.width), right))));
    const int y1 = std::max(y0, static_cast<int>(std::max(0.0F, std::min(static_cast<float>(image_size.height), bottom))));
    return cv::Rect(x0, y0, x1 - x0, y1 - y0);
  }

  std::string className(int class_id) const {
    if (class_id >= 0 && class_id < static_cast<int>(class_names_.size())) {
      return class_names_[class_id];
    }
    return std::string("class_") + std::to_string(class_id);
  }

  static std::string jsonString(const std::string& value) {
    std::ostringstream escaped;
    escaped << '"';
    for (const unsigned char character : value) {
      if (character == '"' || character == '\\') {
        escaped << '\\' << character;
      } else if (character < 0x20) {
        escaped << "\\u" << std::hex << std::setw(4) << std::setfill('0')
                << static_cast<int>(character) << std::dec;
      } else {
        escaped << character;
      }
    }
    escaped << '"';
    return escaped.str();
  }

  std_msgs::String toJson(const std::vector<Detection>& detections, const std_msgs::Header& header) const {
    std::ostringstream json;
    json << std::fixed << std::setprecision(4);
        json << "{\"stamp\":{\"secs\":" << header.stamp.sec << ",\"nsecs\":"
          << header.stamp.nsec << "},\"frame_id\":" << jsonString(header.frame_id)
          << ",\"detections\":[";
    for (std::size_t i = 0; i < detections.size(); ++i) {
      const Detection& detection = detections[i];
      if (i > 0) {
        json << ',';
      }
       json << "{\"class_id\":" << detection.class_id << ",\"class_name\":"
         << jsonString(className(detection.class_id)) << ",\"confidence\":" << detection.confidence
           << ",\"x\":" << detection.box.x << ",\"y\":" << detection.box.y
           << ",\"width\":" << detection.box.width << ",\"height\":" << detection.box.height
           << '}';
    }
    json << "]}";
    std_msgs::String message;
    message.data = json.str();
    return message;
  }

  void imageCallback(const sensor_msgs::ImageConstPtr& message) {
    if (message->encoding != "bgr8" || message->width == 0 || message->height == 0 ||
        message->step < message->width * 3 ||
        message->data.size() < static_cast<std::size_t>(message->step) * message->height) {
      ROS_WARN_THROTTLE(2.0, "Invalid image: expected a non-empty bgr8 image");
      return;
    }

    const cv::Mat image(static_cast<int>(message->height), static_cast<int>(message->width), CV_8UC3,
                        const_cast<unsigned char*>(message->data.data()), message->step);

    try {
      const std::vector<Detection> detections = infer(image);
      std_msgs::String detection_message = toJson(detections, message->header);
      detection_pub_.publish(detection_message);

      if (annotated_pub_.getNumSubscribers() == 0) {
        return;
      }

      cv::Mat annotated = image.clone();
      for (const Detection& detection : detections) {
        cv::rectangle(annotated, detection.box, cv::Scalar(0, 255, 0), 2);
        std::ostringstream label;
        label << className(detection.class_id) << ' ' << std::fixed << std::setprecision(2)
              << detection.confidence;
        cv::putText(annotated, label.str(), detection.box.tl(), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                    cv::Scalar(0, 255, 0), 2);
      }
      sensor_msgs::ImagePtr annotated_message(new sensor_msgs::Image());
      annotated_message->header = message->header;
      annotated_message->height = static_cast<uint32_t>(annotated.rows);
      annotated_message->width = static_cast<uint32_t>(annotated.cols);
      annotated_message->encoding = "bgr8";
      annotated_message->is_bigendian = false;
      annotated_message->step = static_cast<uint32_t>(annotated.cols * annotated.elemSize());
      annotated_message->data.assign(annotated.data,
                 annotated.data + annotated_message->step * annotated_message->height);
      annotated_pub_.publish(annotated_message);
    } catch (const cv::Exception& exception) {
      ROS_ERROR_THROTTLE(2.0, "YOLO inference failed: %s", exception.what());
    } catch (const std::exception& exception) {
      ROS_ERROR_THROTTLE(2.0, "YOLO inference/output processing failed: %s", exception.what());
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  image_transport::ImageTransport image_transport_;
  image_transport::Subscriber image_sub_;
  image_transport::Publisher annotated_pub_;
  ros::Publisher detection_pub_;
  cv::dnn::Net net_;
#ifdef CAM_DETECTION_TENSORRT
  std::unique_ptr<TensorRtBackend> cuda_backend_;
#endif

  std::string image_topic_;
  std::string detection_topic_;
  std::string annotated_image_topic_;
  std::string model_path_;
  std::string engine_path_;
  std::string class_names_path_;
  std::string output_format_;
  std::string output_layout_;
  std::vector<std::string> class_names_;
  int input_width_ = 640;
  int input_height_ = 640;
  int inference_threads_ = 1;
  float confidence_threshold_ = 0.25F;
  float nms_threshold_ = 0.45F;
  bool use_cuda_ = true;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "yolo_onnx_node");
  try {
    YoloOnnxNode node;
    ros::spin();
  } catch (const std::exception&) {
    return 1;
  }
  return 0;
}
