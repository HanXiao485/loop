#pragma once

#include <opencv2/dnn.hpp>
#include <opencv2/dnn/all_layers.hpp>

// OpenCV 4.5 imports ONNX Mul([B,C,N], constant [1,N]) as a
// Scale(axis=1). Scale does not implement ONNX broadcasting, so its
// finalize() tries to address an axis beyond the input rank. Align the
// constant to the last axis, as required by ONNX broadcasting.
inline int fixOnnxSpatialScale(cv::dnn::Net& net, int height, int width) {
  int fixed = 0;
#if CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR <= 5
  const cv::dnn::MatShape input_shape{1, 3, height, width};
  for (const auto& name : net.getLayerNames()) {
    auto layer = net.getLayer(name).dynamicCast<cv::dnn::ScaleLayer>();
    if (!layer || layer->axis != 1 || layer->hasBias || layer->blobs.size() != 1) {
      continue;
    }
    const cv::Mat& weights = layer->blobs.front();
    if (weights.dims != 2 || weights.rows != 1 || weights.cols <= 1) {
      continue;
    }
    std::vector<cv::dnn::MatShape> inputs, outputs;
    net.getLayerShapes(input_shape, net.getLayerId(name), inputs, outputs);
    if (inputs.size() == 1 && inputs[0].size() == 3 &&
        inputs[0][2] == weights.cols && inputs[0][1] != weights.cols) {
      layer->axis = 2;
      ++fixed;
    }
  }
#endif
  return fixed;
}
