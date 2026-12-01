#!/usr/bin/env python3
import importlib.util
from pathlib import Path
import unittest

import numpy as np
from sensor_msgs.msg import Image


spec = importlib.util.spec_from_file_location(
    "depth_node", str(Path(__file__).resolve().parents[1] / "scripts/depth_anything_node.py"))
depth_node = importlib.util.module_from_spec(spec)
spec.loader.exec_module(depth_node)


class PreprocessingTest(unittest.TestCase):
    def test_padded_bgr_normalization(self):
        message = Image(height=1, width=1, encoding="bgr8", step=4,
                        data=bytes([0, 0, 255, 0]))
        image = depth_node.image_to_rgb(message)
        self.assertEqual(image.getpixel((0, 0)), (255, 0, 0))
        blob = depth_node.preprocess(image, 14, 14)
        self.assertEqual(blob.shape, (1, 3, 14, 14))
        np.testing.assert_allclose(blob[0, :, 0, 0],
                                   [(1 - .485) / .229, -.456 / .224, -.406 / .225],
                                   rtol=1e-5)

    def test_rgb_and_mono(self):
        for encoding, data, expected in [
                ("rgb8", [1, 2, 3], (1, 2, 3)),
                ("rgba8", [1, 2, 3, 255], (1, 2, 3)),
                ("bgra8", [3, 2, 1, 255], (1, 2, 3)),
                ("mono8", [42], (42, 42, 42))]:
            message = Image(height=1, width=1, encoding=encoding,
                            step=len(data), data=bytes(data))
            self.assertEqual(depth_node.image_to_rgb(message).getpixel((0, 0)), expected)

    def test_output_message(self):
        values = np.array([[1, 2]], dtype="<f4")
        message = depth_node.image_message(values, Image().header, "32FC1")
        self.assertEqual((message.height, message.width, message.step), (1, 2, 8))
        np.testing.assert_array_equal(np.frombuffer(message.data, dtype="<f4"), [1, 2])

    def test_unsupported_encoding(self):
        with self.assertRaises(ValueError):
            depth_node.image_to_rgb(Image(encoding="16UC1"))


if __name__ == "__main__":
    unittest.main()