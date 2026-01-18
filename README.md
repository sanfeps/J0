# Self-Balancing Robot

A two-wheeled self-balancing robot using reinforcement learning control, trained in Isaac Lab and deployed on ROS2.

## Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│                     Raspberry Pi (ROS2)                         │
│  ┌──────────────┐    ┌──────────────┐    ┌──────────────────┐  │
│  │ Policy Node  │───▶│   ros2_     │───▶│    Hardware      │  │
│  │ (ONNX 60Hz)  │    │  control    │    │    Interface     │  │
│  └──────────────┘    └──────────────┘    └────────┬─────────┘  │
└───────────────────────────────────────────────────┼─────────────┘
                                                    │ Serial
                                                    │ 115200
┌───────────────────────────────────────────────────┼─────────────┐
│                      ESP32 (1kHz)                 │             │
│  ┌──────────────┐    ┌──────────────┐    ┌───────▼──────────┐  │
│  │    Motors    │◀───│  Motor Ctrl  │◀───│ Serial Protocol  │  │
│  │  JGA25-371   │    │    (PWM)     │    │   (Efforts)      │  │
│  └──────────────┘    └──────────────┘    └──────────────────┘  │
│  ┌──────────────┐    ┌──────────────┐                          │
│  │   Encoders   │───▶│  Velocity    │───────────────────────▶  │
│  │   (11 PPR)   │    │  Estimation  │         State            │
│  └──────────────┘    └──────────────┘                          │
│  ┌──────────────┐                                              │
│  │   MPU6050    │───────────────────────────────────────────▶  │
│  └──────────────┘                                              │
└─────────────────────────────────────────────────────────────────┘
```

## Project Structure

```
self_balancing_robot/
├── ros2_ws/                    # ROS2 Humble workspace
│   └── src/
│       ├── balancer_description/   # URDF model
│       ├── balancer_hardware/      # ros2_control interface
│       ├── balancer_policy/        # ONNX inference node
│       └── balancer_bringup/       # Launch files
├── firmware/                   # ESP32 PlatformIO project
│   ├── src/main.cpp
│   ├── include/config.h
│   └── platformio.ini
├── isaac_lab/                  # Training environment
│   └── README.md
├── Dockerfile                  # Development container
└── README.md
```

## Hardware

| Component | Model | Notes |
|-----------|-------|-------|
| Controller | Raspberry Pi 4/5 | Runs ROS2 |
| MCU | ESP32 | Real-time motor control |
| Motors | JGA25-371 | With 11 PPR encoder |
| IMU | MPU6050 | 6-axis accelerometer/gyroscope |
| Motor Driver | L298N or similar | H-bridge |

## Quick Start

### 1. ESP32 Firmware

```bash
cd firmware
pip install platformio
pio run -t upload
```

### 2. ROS2 Workspace

```bash
cd ros2_ws

# Build
colcon build --symlink-install
source install/setup.bash

# Run (with trained model)
ros2 launch balancer_bringup robot.launch.py model_path:=/path/to/policy.onnx
```

### 3. Development with Docker

```bash
cd ros2_ws
docker build -t balancer .
docker run -it --rm \
    -v $(pwd):/ws \
    -v /path/to/model:/model \
    --device=/dev/ttyUSB0 \
    balancer
```

## Control Flow

1. **Isaac Lab** trains a balancing policy using PPO
2. Policy exported to **ONNX** format
3. **Policy Node** (ROS2) loads ONNX model
4. At 60Hz, policy receives observations and outputs effort commands
5. **ros2_control** sends efforts to hardware interface
6. **Hardware Interface** sends commands to ESP32 via serial
7. **ESP32** applies PWM at 1kHz, reads encoders and IMU
8. State sent back to ROS2 for next observation

## Observation Space

| Index | Name | Source |
|-------|------|--------|
| 0 | left_wheel_vel | ESP32 encoder |
| 1 | right_wheel_vel | ESP32 encoder |
| 2-4 | projected_gravity | Computed from IMU orientation |
| 5-7 | angular_velocity | ESP32 IMU gyroscope |

## License

MIT
