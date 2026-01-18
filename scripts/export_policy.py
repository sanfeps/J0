#!/usr/bin/env python3
"""
Export a trained policy from Isaac Lab to ONNX format.

Usage:
    python export_policy.py --checkpoint /path/to/model.pt --output policy.onnx

The exported model expects observations in the order defined during training.
Typical observation vector for self-balancing robot:
    [pitch, pitch_rate, roll, roll_rate, yaw_rate, left_vel, right_vel, prev_action_l, prev_action_r]
"""

import argparse
import json
from pathlib import Path

import torch
import torch.nn as nn


def load_checkpoint(checkpoint_path: str) -> dict:
    """Load checkpoint from file."""
    checkpoint = torch.load(checkpoint_path, map_location="cpu")
    return checkpoint


def export_to_onnx(
    model: nn.Module,
    output_path: str,
    obs_dim: int,
    action_dim: int = 2,
):
    """Export PyTorch model to ONNX format."""
    model.eval()

    dummy_input = torch.randn(1, obs_dim)

    torch.onnx.export(
        model,
        dummy_input,
        output_path,
        export_params=True,
        opset_version=11,
        do_constant_folding=True,
        input_names=["observations"],
        output_names=["actions"],
        dynamic_axes={
            "observations": {0: "batch_size"},
            "actions": {0: "batch_size"},
        },
    )
    print(f"Model exported to {output_path}")


def export_normalization_stats(
    obs_mean: list,
    obs_std: list,
    output_path: str,
):
    """Export observation normalization statistics."""
    stats = {
        "obs_mean": obs_mean,
        "obs_std": obs_std,
    }

    with open(output_path, "w") as f:
        json.dump(stats, f, indent=2)

    print(f"Normalization stats exported to {output_path}")


class SimpleMLP(nn.Module):
    """Example MLP policy network matching typical Isaac Lab structure."""

    def __init__(self, obs_dim: int, action_dim: int, hidden_dims: list = [256, 128, 64]):
        super().__init__()

        layers = []
        prev_dim = obs_dim

        for hidden_dim in hidden_dims:
            layers.extend([
                nn.Linear(prev_dim, hidden_dim),
                nn.ELU(),
            ])
            prev_dim = hidden_dim

        layers.append(nn.Linear(prev_dim, action_dim))

        self.network = nn.Sequential(*layers)

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        return self.network(obs)


def main():
    parser = argparse.ArgumentParser(description="Export Isaac Lab policy to ONNX")
    parser.add_argument("--checkpoint", required=True, help="Path to checkpoint file")
    parser.add_argument("--output", required=True, help="Output ONNX file path")
    parser.add_argument("--obs_dim", type=int, default=9, help="Observation dimension")
    parser.add_argument("--action_dim", type=int, default=2, help="Action dimension")
    parser.add_argument("--hidden_dims", type=int, nargs="+", default=[256, 128, 64])
    parser.add_argument("--export_stats", action="store_true", help="Export normalization stats")
    args = parser.parse_args()

    print(f"Loading checkpoint: {args.checkpoint}")
    checkpoint = load_checkpoint(args.checkpoint)

    # Create model with same architecture as training
    model = SimpleMLP(args.obs_dim, args.action_dim, args.hidden_dims)

    # Load weights - adjust key based on your training framework
    # For RSL-RL / RL-Games, the key structure may vary
    if "model_state_dict" in checkpoint:
        model.load_state_dict(checkpoint["model_state_dict"])
    elif "actor" in checkpoint:
        model.load_state_dict(checkpoint["actor"])
    elif "policy" in checkpoint:
        model.load_state_dict(checkpoint["policy"])
    else:
        # Try loading directly
        model.load_state_dict(checkpoint)

    export_to_onnx(model, args.output, args.obs_dim, args.action_dim)

    if args.export_stats:
        stats_path = Path(args.output).with_suffix(".json")

        # Extract normalization stats if available
        obs_mean = checkpoint.get("obs_rms_mean", [0.0] * args.obs_dim)
        obs_std = checkpoint.get("obs_rms_std", [1.0] * args.obs_dim)

        if isinstance(obs_mean, torch.Tensor):
            obs_mean = obs_mean.tolist()
        if isinstance(obs_std, torch.Tensor):
            obs_std = obs_std.tolist()

        export_normalization_stats(obs_mean, obs_std, str(stats_path))

    # Verify export
    print("\nVerifying exported model...")
    import onnx
    onnx_model = onnx.load(args.output)
    onnx.checker.check_model(onnx_model)
    print("Model verification passed!")

    # Print model info
    print(f"\nModel info:")
    print(f"  Input: {[i.name for i in onnx_model.graph.input]}")
    print(f"  Output: {[o.name for o in onnx_model.graph.output]}")
    print(f"  Obs dim: {args.obs_dim}")
    print(f"  Action dim: {args.action_dim}")


if __name__ == "__main__":
    main()
