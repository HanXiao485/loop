#pragma once

#include <NvInfer.h>
#include <NvOnnxParser.h>
#include <cuda_runtime_api.h>
#include <opencv2/core.hpp>
#include <ros/ros.h>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

class TensorRtBackend {
  class Logger : public nvinfer1::ILogger {
    void log(Severity severity, const char* message) noexcept override {
      if (severity <= Severity::kWARNING) ROS_WARN("TensorRT: %s", message);
    }
  };
  static void check(cudaError_t status) {
    if (status != cudaSuccess) throw std::runtime_error(cudaGetErrorString(status));
  }
  struct DeviceBuffer {
    void* data = nullptr;
    ~DeviceBuffer() { if (data) cudaFree(data); }
  };
 public:
  TensorRtBackend(const std::string& model, const std::string& engine_path, int height, int width) {
    int count = 0;
    check(cudaGetDeviceCount(&count));
    if (count == 0) throw std::runtime_error("No CUDA device available");
    check(cudaSetDevice(0));
    cudaDeviceProp properties{};
    check(cudaGetDeviceProperties(&properties, 0));
    std::ifstream engine_file(engine_path.c_str(), std::ios::binary | std::ios::ate);
    if (engine_file) {
      const std::streamsize engine_size = engine_file.tellg();
      if (engine_size <= 0) throw std::runtime_error("TensorRT engine file is empty: " + engine_path);
      std::vector<char> engine_data(static_cast<std::size_t>(engine_size));
      engine_file.seekg(0, std::ios::beg);
      if (!engine_file.read(engine_data.data(), engine_size))
        throw std::runtime_error("Cannot read TensorRT engine: " + engine_path);
      std::unique_ptr<nvinfer1::IRuntime> runtime(nvinfer1::createInferRuntime(logger_));
      if (!runtime) throw std::runtime_error("Cannot create TensorRT runtime");
      engine_.reset(runtime->deserializeCudaEngine(engine_data.data(), engine_data.size()));
      if (!engine_) throw std::runtime_error("Cannot deserialize TensorRT engine: " + engine_path);
      ROS_INFO("Loaded TensorRT engine: %s", engine_path.c_str());
    } else {
      ROS_INFO("Building TensorRT CUDA engine on %s (this may take several minutes)", properties.name);
    std::unique_ptr<nvinfer1::IBuilder> builder(nvinfer1::createInferBuilder(logger_));
    if (!builder) throw std::runtime_error("Cannot create TensorRT builder");
    std::unique_ptr<nvinfer1::INetworkDefinition> network(builder->createNetworkV2(
        1U << static_cast<unsigned>(nvinfer1::NetworkDefinitionCreationFlag::kEXPLICIT_BATCH)));
    if (!network) throw std::runtime_error("Cannot create TensorRT network");
    std::unique_ptr<nvonnxparser::IParser> parser(nvonnxparser::createParser(*network, logger_));
    if (!parser || !parser->parseFromFile(model.c_str(), static_cast<int>(nvinfer1::ILogger::Severity::kWARNING)))
      throw std::runtime_error("TensorRT could not parse ONNX model: " + model);
    if (network->getNbInputs() != 1 || network->getNbOutputs() != 1)
      throw std::runtime_error("TensorRT requires one image input and one detection output");
    const auto input = network->getInput(0)->getDimensions();
    if (input.nbDims != 4 || input.d[0] != 1 || input.d[1] != 3 || input.d[2] != height || input.d[3] != width)
      throw std::runtime_error("TensorRT requires static float32 input [1,3,input_height,input_width]");
    std::unique_ptr<nvinfer1::IBuilderConfig> config(builder->createBuilderConfig());
    if (!config) throw std::runtime_error("Cannot create TensorRT builder config");
    config->setMemoryPoolLimit(nvinfer1::MemoryPoolType::kWORKSPACE, 512ULL << 20);
    engine_.reset(builder->buildEngineWithConfig(*network, *config));
    if (!engine_) throw std::runtime_error("TensorRT engine build failed");
      std::unique_ptr<nvinfer1::IHostMemory> serialized_engine(engine_->serialize());
      if (!serialized_engine) throw std::runtime_error("Cannot serialize TensorRT engine");
      std::ofstream output(engine_path.c_str(), std::ios::binary);
      if (!output.write(static_cast<const char*>(serialized_engine->data()), serialized_engine->size()))
        throw std::runtime_error("Cannot save TensorRT engine: " + engine_path);
      ROS_INFO("Saved TensorRT engine: %s", engine_path.c_str());
    }
    context_.reset(engine_->createExecutionContext());
    if (!context_) throw std::runtime_error("Cannot create TensorRT execution context");
    if (engine_->getNbBindings() != 2) throw std::runtime_error("Unexpected TensorRT bindings");
    bindings_.resize(2, nullptr);
    for (int i = 0; i < 2; ++i) {
      if (engine_->getBindingDataType(i) != nvinfer1::DataType::kFLOAT)
        throw std::runtime_error("Expected float32 TensorRT bindings");
      const auto dims = engine_->getBindingDimensions(i);
      std::size_t size = 1;
      for (int d = 0; d < dims.nbDims; ++d) {
        if (dims.d[d] <= 0) throw std::runtime_error("Dynamic TensorRT bindings are unsupported");
        size *= dims.d[d];
      }
      if (engine_->bindingIsInput(i)) {
        input_bytes_ = size * sizeof(float);
        check(cudaMalloc(&input_buffer_.data, input_bytes_));
        bindings_[i] = input_buffer_.data;
      } else {
        std::vector<int> shape(dims.d, dims.d + dims.nbDims);
        if ((shape.size() != 2 && shape.size() != 3) || (shape.size() == 3 && shape[0] != 1))
          throw std::runtime_error("Expected detection output [1,C,N], [1,N,C], or [N,C]");
        output_.create(static_cast<int>(shape.size()), shape.data(), CV_32F);
        check(cudaMalloc(&output_buffer_.data, size * sizeof(float)));
        bindings_[i] = output_buffer_.data;
      }
    }
    ROS_INFO("CUDA inference ready: TensorRT %d.%d.%d, GPU=%s", NV_TENSORRT_MAJOR,
             NV_TENSORRT_MINOR, NV_TENSORRT_PATCH, properties.name);
  }

  cv::Mat forward(const cv::Mat& blob) {
    if (!blob.isContinuous() || blob.type() != CV_32F || blob.total() * sizeof(float) != input_bytes_)
      throw std::runtime_error("Invalid TensorRT image blob");
    check(cudaMemcpy(input_buffer_.data, blob.ptr<float>(), input_bytes_, cudaMemcpyHostToDevice));
    if (!context_->executeV2(bindings_.data())) throw std::runtime_error("TensorRT CUDA inference failed");
    check(cudaMemcpy(output_.ptr<float>(), output_buffer_.data, output_.total() * sizeof(float), cudaMemcpyDeviceToHost));
    return output_;
  }
 private:
  Logger logger_;
  std::unique_ptr<nvinfer1::ICudaEngine> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext> context_;
  DeviceBuffer input_buffer_, output_buffer_;
  std::vector<void*> bindings_;
  std::size_t input_bytes_ = 0;
  cv::Mat output_;
};
