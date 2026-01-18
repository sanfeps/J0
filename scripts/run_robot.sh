#!/bin/bash
set -e

cd "$(dirname "$0")/../ros2_ws"

source /opt/ros/humble/setup.bash
source install/setup.bash

MODEL_PATH="${1:-}"

if [ -z "$MODEL_PATH" ]; then
    echo "Usage: $0 <path_to_onnx_model>"
    echo "Example: $0 /home/user/models/policy.onnx"
    exit 1
fi

ros2 launch balancer_bringup robot.launch.py model_path:="$MODEL_PATH"
