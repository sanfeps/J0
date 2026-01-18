# Isaac Lab Training

Reinforcement learning training environment for the self-balancing robot.

## Overview

This directory contains the Isaac Lab/Isaac Sim configuration for training the balancing policy using PPO.

## Observation Space (8 dimensions)

| Index | Observation | Description |
|-------|-------------|-------------|
| 0-1 | wheel_vel | Left and right wheel velocities (rad/s) |
| 2-4 | proj_gravity | Projected gravity vector in body frame |
| 5-7 | ang_vel | Angular velocity in body frame (rad/s) |

## Action Space (2 dimensions)

| Index | Action | Range |
|-------|--------|-------|
| 0 | left_effort | ±10 Nm |
| 1 | right_effort | ±10 Nm |

## Training Parameters

```python
dt = 1/120  # Simulation timestep
decimation = 2  # Policy runs at 60 Hz
action_scale = 10.0  # Scale factor for effort
```

## Export to ONNX

After training, export the model:

```python
from omni.isaac.lab.envs import ManagerBasedRLEnv

# Export trained policy to ONNX
torch.onnx.export(
    policy,
    dummy_input,
    "policy.onnx",
    input_names=["obs"],
    output_names=["actions"],
    dynamic_axes={"obs": {0: "batch"}, "actions": {0: "batch"}}
)
```

## Directory Structure

```
isaac_lab/
├── README.md
├── envs/
│   └── two_wheel_env_cfg.py    # Environment configuration
├── agents/
│   └── ppo_cfg.py              # PPO training config
└── models/
    └── policy.onnx             # Exported model (after training)
```

## Resources

- [Isaac Lab Documentation](https://isaac-sim.github.io/IsaacLab/)
- [RSL RL Library](https://github.com/leggedrobotics/rsl_rl)
