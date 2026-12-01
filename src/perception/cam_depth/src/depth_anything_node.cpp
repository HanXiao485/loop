#include <NvInfer.h>
#include <cuda_runtime_api.h>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <ros/ros.h>
#include <sensor_msgs/Image.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

class TensorLogger : public nvinfer1::ILogger {
 public:
  void log(Severity severity, const char* text) noexcept override {
    if (severity <= Severity::kWARNING) {
      std::cerr << "TensorRT: " << text << std::endl;
    }
  }
};

void checkCuda(cudaError_t result) {
  if (result != cudaSuccess) {
    throw std::runtime_error(cudaGetErrorString(result));
  }
}

struct DeviceBuffer {
  void* data = nullptr;
  ~DeviceBuffer() { if (data) cudaFree(data); }
};

struct CudaStream {
  cudaStream_t stream = nullptr;
  ~CudaStream() { if (stream) cudaStreamDestroy(stream); }
};

std::size_t volume(const nvinfer1::Dims& dimensions) {
  std::size_t count = 1;
  for (int axis = 0; axis < dimensions.nbDims; ++axis) {
    if (dimensions.d[axis] <= 0) throw std::runtime_error("Dynamic engine dimensions are unsupported");
    count *= dimensions.d[axis];
  }
  return count;
}

class DepthAnythingNode {
 public:
  DepthAnythingNode() : private_nh_("~") {
    std::string engine_path;
    private_nh_.param<std::string>("engine_path", engine_path, "");
    private_nh_.param("input_width", width_, 518);
    private_nh_.param("input_height", height_, 518);
    private_nh_.param("max_depth_m", max_depth_, 80.0);
    int device = 0;
    private_nh_.param("gpu_device", device, 0);
    if (width_ <= 0 || height_ <= 0 || !std::isfinite(max_depth_) || max_depth_ <= 0) {
      throw std::runtime_error("Invalid input dimensions or max_depth_m");
    }
    checkCuda(cudaSetDevice(device));
    cudaDeviceProp properties{};
    checkCuda(cudaGetDeviceProperties(&properties, device));
    std::ifstream file(engine_path, std::ios::binary);
    if (!file) throw std::runtime_error("Cannot open TensorRT engine: " + engine_path);
    std::vector<char> serialized((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    runtime_.reset(nvinfer1::createInferRuntime(logger_));
    if (!runtime_) throw std::runtime_error("Cannot create TensorRT runtime");
    engine_.reset(runtime_->deserializeCudaEngine(serialized.data(), serialized.size()));
    if (!engine_) throw std::runtime_error("Cannot deserialize engine; rebuild on this GPU with the installed TensorRT version");
    if (engine_->getNbBindings() != 2) throw std::runtime_error("Expected one input and one output binding");
    for (int index = 0; index < 2; ++index) {
      if (engine_->getBindingDataType(index) != nvinfer1::DataType::kFLOAT ||
          engine_->getLocation(index) != nvinfer1::TensorLocation::kDEVICE ||
          engine_->getBindingFormat(index) != nvinfer1::TensorFormat::kLINEAR) {
        throw std::runtime_error("Engine bindings must be linear FP32 device tensors");
      }
      if (engine_->bindingIsInput(index)) input_index_ = index;
      else output_index_ = index;
    }
    if (input_index_ < 0 || output_index_ < 0) throw std::runtime_error("Invalid engine bindings");
    const auto input_shape = engine_->getBindingDimensions(input_index_);
    const auto output_shape = engine_->getBindingDimensions(output_index_);
    if (input_shape.nbDims != 4 || input_shape.d[0] != 1 || input_shape.d[1] != 3 ||
        input_shape.d[2] != height_ || input_shape.d[3] != width_ ||
        output_shape.nbDims != 3 || output_shape.d[0] != 1 ||
        output_shape.d[1] != height_ || output_shape.d[2] != width_) {
      throw std::runtime_error("Engine shapes do not match configured NCHW input and NHW depth output");
    }
    input_.resize(volume(input_shape));
    output_.resize(volume(output_shape));
    checkCuda(cudaMalloc(&input_device_.data, input_.size() * sizeof(float)));
    checkCuda(cudaMalloc(&output_device_.data, output_.size() * sizeof(float)));
    bindings_[input_index_] = input_device_.data;
    bindings_[output_index_] = output_device_.data;
    checkCuda(cudaStreamCreate(&stream_.stream));
    context_.reset(engine_->createExecutionContext());
    if (!context_) throw std::runtime_error("Cannot create TensorRT execution context");
    cv::setNumThreads(1);
    std::string image_topic, depth_topic, visualization_topic;
    private_nh_.param<std::string>("image_topic", image_topic, "/cam_detection/image_raw");
    private_nh_.param<std::string>("depth_topic", depth_topic, "/cam_depth/depth");
    private_nh_.param<std::string>("depth_visualization_topic", visualization_topic, "/cam_depth/depth_visualization");
    depth_publisher_ = nh_.advertise<sensor_msgs::Image>(depth_topic, 1);
    visualization_publisher_ = nh_.advertise<sensor_msgs::Image>(visualization_topic, 1);
    subscriber_ = nh_.subscribe(image_topic, 1, &DepthAnythingNode::callback, this);
    ROS_INFO("cam_depth ready: TensorRT GPU=%d (%s), FP32, input=%dx%d, engine=%s",
             device, properties.name, width_, height_, engine_path.c_str());
  }

 private:
  void prepare(const sensor_msgs::Image& message) {
    int channels = 0;
    if (message.encoding == "bgr8" || message.encoding == "rgb8") channels = 3;
    if (message.encoding == "bgra8" || message.encoding == "rgba8") channels = 4;
    if (message.encoding == "mono8") channels = 1;
    if (!channels || !message.width || !message.height ||
        message.step < static_cast<std::size_t>(message.width) * channels ||
        message.data.size() < static_cast<std::size_t>(message.step) * message.height) {
      throw std::runtime_error("Unsupported image encoding or invalid image layout: " + message.encoding);
    }
    cv::Mat source(message.height, message.width, CV_MAKETYPE(CV_8U, channels),
                   const_cast<unsigned char*>(message.data.data()), message.step);
    cv::Mat rgb;
    if (message.encoding == "bgr8") cv::cvtColor(source, rgb, cv::COLOR_BGR2RGB);
    else if (message.encoding == "bgra8") cv::cvtColor(source, rgb, cv::COLOR_BGRA2RGB);
    else if (message.encoding == "rgba8") cv::cvtColor(source, rgb, cv::COLOR_RGBA2RGB);
    else if (channels == 1) cv::cvtColor(source, rgb, cv::COLOR_GRAY2RGB);
    else rgb = source;
    cv::Mat resized;
    cv::resize(rgb, resized, cv::Size(width_, height_), 0, 0, cv::INTER_CUBIC);
    const float means[] = {0.485F, 0.456F, 0.406F};
    const float deviations[] = {0.229F, 0.224F, 0.225F};
    const std::size_t plane = static_cast<std::size_t>(width_) * height_;
    for (int row = 0; row < height_; ++row) {
      const auto* pixels = resized.ptr<cv::Vec3b>(row);
      for (int column = 0; column < width_; ++column) {
        for (int channel = 0; channel < 3; ++channel) {
          input_[channel * plane + row * width_ + column] =
              (pixels[column][channel] / 255.0F - means[channel]) / deviations[channel];
        }
      }
    }
  }

  sensor_msgs::ImagePtr makeMessage(const cv::Mat& values, const std_msgs::Header& header,
                                   const std::string& encoding) {
    sensor_msgs::ImagePtr message(new sensor_msgs::Image);
    message->header = header;
    message->height = values.rows;
    message->width = values.cols;
    message->encoding = encoding;
    const unsigned short endian_test = 1;
    message->is_bigendian = *reinterpret_cast<const unsigned char*>(&endian_test) == 0;
    message->step = values.cols * values.elemSize();
    message->data.resize(static_cast<std::size_t>(message->step) * message->height);
    for (int row = 0; row < values.rows; ++row) {
      std::memcpy(message->data.data() + row * message->step, values.ptr(row), message->step);
    }
    return message;
  }

  void callback(const sensor_msgs::ImageConstPtr& message) {
    try {
      const auto started = std::chrono::steady_clock::now();
      prepare(*message);
      const auto gpu_started = std::chrono::steady_clock::now();
      checkCuda(cudaMemcpyAsync(input_device_.data, input_.data(), input_.size() * sizeof(float),
                                cudaMemcpyHostToDevice, stream_.stream));
      if (!context_->enqueueV2(bindings_, stream_.stream, nullptr)) {
        throw std::runtime_error("TensorRT enqueueV2 failed");
      }
      checkCuda(cudaMemcpyAsync(output_.data(), output_device_.data, output_.size() * sizeof(float),
                                cudaMemcpyDeviceToHost, stream_.stream));
      checkCuda(cudaStreamSynchronize(stream_.stream));
      const double gpu_ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - gpu_started).count();
      if (!std::all_of(output_.begin(), output_.end(), [](float value) { return std::isfinite(value); })) {
        throw std::runtime_error("TensorRT returned non-finite depth values");
      }
      cv::Mat model_depth(height_, width_, CV_32FC1, output_.data()), depth, visualization;
      cv::resize(model_depth, depth, cv::Size(message->width, message->height), 0, 0, cv::INTER_CUBIC);
      cv::max(depth, 0, depth);
      depth.convertTo(visualization, CV_8UC1, 255.0 / max_depth_);
      depth_publisher_.publish(makeMessage(depth, message->header, "32FC1"));
      visualization_publisher_.publish(makeMessage(visualization, message->header, "mono8"));
      ROS_INFO_THROTTLE(10, "Depth GPU published: %ux%u, inference+transfer=%.1fms, total=%.1fms",
                        message->width, message->height, gpu_ms,
                        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count());
    } catch (const std::exception& error) {
      cudaStreamSynchronize(stream_.stream);
      ROS_ERROR_THROTTLE(2, "Depth GPU inference failed: %s", error.what());
    }
  }

  ros::NodeHandle nh_, private_nh_;
  ros::Subscriber subscriber_;
  ros::Publisher depth_publisher_, visualization_publisher_;
  TensorLogger logger_;
  std::unique_ptr<nvinfer1::IRuntime> runtime_;
  std::unique_ptr<nvinfer1::ICudaEngine> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext> context_;
  DeviceBuffer input_device_, output_device_;
  CudaStream stream_;
  std::vector<float> input_, output_;
  void* bindings_[2] = {nullptr, nullptr};
  int input_index_ = -1, output_index_ = -1;
  int width_ = 518, height_ = 518;
  double max_depth_ = 80;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "cam_depth");
  try {
    DepthAnythingNode node;
    ros::spin();
  } catch (const std::exception& error) {
    std::cerr << "Failed to start cam_depth GPU: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}