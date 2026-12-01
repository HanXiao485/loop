#!/usr/bin/env python3
import sys
import threading
import time

import numpy as np
import onnxruntime as ort
from PIL import Image
import rospy
from sensor_msgs.msg import Image as ImageMessage


def image_to_rgb(message):
    channels = {"bgr8": 3, "rgb8": 3, "bgra8": 4, "rgba8": 4, "mono8": 1}
    if message.encoding not in channels:
        raise ValueError("Unsupported image encoding: " + message.encoding)
    channel_count = channels[message.encoding]
    if message.step < message.width * channel_count:
        raise ValueError("Image step is smaller than its pixel row")
    rows = np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.step)
    pixels = rows[:, :message.width * channel_count].reshape(
        message.height, message.width, channel_count)
    if channel_count == 1:
        pixels = np.repeat(pixels, 3, axis=2)
    elif message.encoding.startswith("bgr"):
        pixels = pixels[:, :, :3][:, :, ::-1]
    else:
        pixels = pixels[:, :, :3]
    return Image.fromarray(pixels, "RGB")


def preprocess(image, width, height):
    pixels = np.asarray(image.resize((width, height), Image.Resampling.BICUBIC),
                        dtype=np.float32) / 255.0
    pixels = (pixels - np.array([0.485, 0.456, 0.406], dtype=np.float32)) / np.array(
        [0.229, 0.224, 0.225], dtype=np.float32)
    return np.ascontiguousarray(pixels.transpose(2, 0, 1)[None])


def image_message(values, header, encoding):
    message = ImageMessage()
    message.header = header
    message.height, message.width = values.shape
    message.encoding = encoding
    message.is_bigendian = False
    message.step = message.width * values.dtype.itemsize
    message.data = values.tobytes()
    return message


class DepthAnythingNode:
    def __init__(self):
        self.width = int(rospy.get_param("~input_width", 518))
        self.height = int(rospy.get_param("~input_height", 518))
        self.max_depth = float(rospy.get_param("~max_depth_m", 80.0))
        threads = int(rospy.get_param("~inference_threads", 1))
        if min(self.width, self.height, threads) <= 0 or not np.isfinite(self.max_depth) or self.max_depth <= 0:
            raise ValueError("Input dimensions, inference_threads and max_depth_m must be positive")
        options = ort.SessionOptions()
        options.intra_op_num_threads = threads
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(rospy.get_param("~model_path"),
                                           sess_options=options,
                                           providers=["CPUExecutionProvider"])
        model_input = self.session.get_inputs()[0]
        expected_shape = [1, 3, self.height, self.width]
        if any(isinstance(actual, int) and actual != expected
               for actual, expected in zip(model_input.shape, expected_shape)) or len(model_input.shape) != 4:
            raise ValueError("Model input {} does not match {}".format(model_input.shape, expected_shape))
        self.input_name = model_input.name
        self.output_name = self.session.get_outputs()[0].name
        self.condition = threading.Condition()
        self.pending = None
        self.depth_publisher = rospy.Publisher(
            rospy.get_param("~depth_topic", "/cam_depth/depth"), ImageMessage, queue_size=1)
        self.visualization_publisher = rospy.Publisher(
            rospy.get_param("~depth_visualization_topic", "/cam_depth/depth_visualization"),
            ImageMessage, queue_size=1)
        topic = rospy.get_param("~image_topic", "/cam_detection/image_raw")
        self.subscriber = rospy.Subscriber(topic, ImageMessage, self.receive,
                                           queue_size=1, buff_size=32 * 1024 * 1024)
        rospy.loginfo("cam_depth ready: image=%s input=%dx%d backend=ONNXRuntime/CPU threads=%d",
                      topic, self.width, self.height, threads)

    def receive(self, message):
        with self.condition:
            self.pending = message
            self.condition.notify()

    def run(self):
        while not rospy.is_shutdown():
            with self.condition:
                if self.pending is None:
                    self.condition.wait(timeout=0.5)
                    continue
                message, self.pending = self.pending, None
            try:
                started = time.monotonic()
                image = image_to_rgb(message)
                output = self.session.run([self.output_name], {
                    self.input_name: preprocess(image, self.width, self.height)})[0]
                if output.size != self.width * self.height or not np.isfinite(output).all():
                    raise ValueError("Depth model returned an invalid shape or non-finite values")
                depth = np.asarray(Image.fromarray(output.reshape(self.height, self.width)).resize(
                    image.size, Image.Resampling.BICUBIC), dtype=np.float32)
                depth = np.maximum(depth, 0).astype("<f4")
                visualization = (np.clip(depth / self.max_depth, 0, 1) * 255).astype(np.uint8)
                self.depth_publisher.publish(image_message(depth, message.header, "32FC1"))
                self.visualization_publisher.publish(image_message(visualization, message.header, "mono8"))
                rospy.loginfo_throttle(10, "Depth published: %dx%d, %.2fs/frame, range %.2f..%.2fm",
                                      message.width, message.height, time.monotonic() - started,
                                      float(depth.min()), float(depth.max()))
            except Exception as error:
                rospy.logerr_throttle(2, "Depth inference failed: %s", error)


if __name__ == "__main__":
    rospy.init_node("cam_depth")
    try:
        DepthAnythingNode().run()
    except rospy.ROSInterruptException:
        pass
    except Exception as error:
        print("Failed to start cam_depth: {}".format(error), file=sys.stderr)
        rospy.logfatal("Failed to start cam_depth: %s", error)
        sys.exit(1)