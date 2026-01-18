#!/usr/bin/env python3
"""Create a dummy ONNX model for testing the policy_node."""

import numpy as np

try:
    import onnx
    from onnx import helper, TensorProto
except ImportError:
    print("Installing onnx...")
    import subprocess
    subprocess.check_call(["pip", "install", "onnx"])
    import onnx
    from onnx import helper, TensorProto


def create_dummy_policy(obs_dim: int = 9, action_dim: int = 2, output_path: str = "dummy_policy.onnx"):
    """
    Creates a simple ONNX model that outputs zeros.
    Just for testing that the inference pipeline works.
    """
    # Input: observations [batch, obs_dim]
    X = helper.make_tensor_value_info("observations", TensorProto.FLOAT, [1, obs_dim])

    # Output: actions [batch, action_dim]
    Y = helper.make_tensor_value_info("actions", TensorProto.FLOAT, [1, action_dim])

    # Simple linear layer weights (initialized to small values for gentle output)
    W_values = np.random.randn(obs_dim, action_dim).astype(np.float32) * 0.01
    W = helper.make_tensor("W", TensorProto.FLOAT, [obs_dim, action_dim], W_values.flatten())

    B_values = np.zeros(action_dim).astype(np.float32)
    B = helper.make_tensor("B", TensorProto.FLOAT, [action_dim], B_values)

    # MatMul + Add = Linear layer
    matmul_node = helper.make_node("MatMul", ["observations", "W"], ["matmul_out"])
    add_node = helper.make_node("Add", ["matmul_out", "B"], ["actions"])

    # Create graph
    graph = helper.make_graph(
        [matmul_node, add_node],
        "dummy_policy",
        [X],
        [Y],
        [W, B]
    )

    # Create model
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 11)])
    model.ir_version = 8

    # Validate and save
    onnx.checker.check_model(model)
    onnx.save(model, output_path)

    print(f"Created dummy model: {output_path}")
    print(f"  Input:  observations [{1}, {obs_dim}]")
    print(f"  Output: actions [{1}, {action_dim}]")

    # Test inference
    try:
        import onnxruntime as ort
        session = ort.InferenceSession(output_path)
        dummy_input = np.random.randn(1, obs_dim).astype(np.float32)
        result = session.run(None, {"observations": dummy_input})
        print(f"  Test inference OK: {result[0]}")
    except ImportError:
        print("  (onnxruntime not installed, skipping inference test)")


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--obs_dim", type=int, default=9)
    parser.add_argument("--action_dim", type=int, default=2)
    parser.add_argument("--output", type=str, default="dummy_policy.onnx")
    args = parser.parse_args()

    create_dummy_model(args.obs_dim, args.action_dim, args.output)
