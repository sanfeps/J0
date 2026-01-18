#!/bin/bash
set -e

cd "$(dirname "$0")/../ros2_ws"

source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch balancer_bringup robot.launch.py use_mock_hardware:=true
