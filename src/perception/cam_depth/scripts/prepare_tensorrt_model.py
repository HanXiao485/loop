#!/usr/bin/env python3
import argparse
from pathlib import Path

import numpy as np
import onnx
from onnx import helper, numpy_helper
import onnxruntime as ort


def convert(source, destination):
    model = onnx.load(str(source))
    nodes = []
    count = 0
    for node in model.graph.node:
        if node.op_type != "LayerNormalization":
            nodes.append(node)
            continue
        attributes = {attribute.name: helper.get_attribute_value(attribute)
                      for attribute in node.attribute}
        if attributes.get("axis", -1) != -1 or len(node.output) != 1:
            raise ValueError("Only single-output, last-axis LayerNormalization is supported")
        prefix = "cam_depth_layernorm_{}".format(count)
        epsilon = prefix + "_epsilon"
        model.graph.initializer.append(numpy_helper.from_array(
            np.array(attributes.get("epsilon", 1e-5), dtype=np.float32), epsilon))
        operations = [
            ("ReduceMean", [node.input[0]], "mean", {"axes": [-1], "keepdims": 1}),
            ("Sub", [node.input[0], prefix + "_mean"], "centered", {}),
            ("Mul", [prefix + "_centered", prefix + "_centered"], "squared", {}),
            ("ReduceMean", [prefix + "_squared"], "variance", {"axes": [-1], "keepdims": 1}),
            ("Add", [prefix + "_variance", epsilon], "stabilized", {}),
            ("Sqrt", [prefix + "_stabilized"], "stddev", {}),
            ("Div", [prefix + "_centered", prefix + "_stddev"], "normalized", {}),
            ("Mul", [prefix + "_normalized", node.input[1]], "scaled", {}),
        ]
        for operation, inputs, suffix, kwargs in operations:
            nodes.append(helper.make_node(operation, inputs, [prefix + "_" + suffix],
                                          name=prefix + "_" + suffix, **kwargs))
        if len(node.input) > 2 and node.input[2]:
            nodes.append(helper.make_node("Add", [prefix + "_scaled", node.input[2]],
                                          list(node.output), name=prefix + "_output"))
        else:
            nodes.append(helper.make_node("Identity", [prefix + "_scaled"], list(node.output)))
        count += 1
    del model.graph.node[:]
    model.graph.node.extend(nodes)
    onnx.checker.check_model(model)
    onnx.save(model, str(destination))
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    original = ort.InferenceSession(str(source), sess_options=options,
                                   providers=["CPUExecutionProvider"])
    converted = ort.InferenceSession(str(destination), sess_options=options,
                                    providers=["CPUExecutionProvider"])
    for seed in (0, 1):
        tensor = np.random.default_rng(seed).normal(size=(1, 3, 518, 518)).astype(np.float32)
        expected = original.run(None, {original.get_inputs()[0].name: tensor})[0]
        actual = converted.run(None, {converted.get_inputs()[0].name: tensor})[0]
        np.testing.assert_allclose(actual, expected, rtol=1e-3, atol=1e-3)
        print("PASS seed={} max_abs_error={:.6f}".format(seed, np.max(np.abs(actual - expected))), flush=True)
    print("Converted {} LayerNormalization nodes: {}".format(count, destination))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("destination", type=Path)
    arguments = parser.parse_args()
    convert(arguments.source, arguments.destination)