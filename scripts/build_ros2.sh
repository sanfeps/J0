#!/bin/bash
set -e

cd "$(dirname "$0")/../ros2_ws"

colcon build --symlink-install

echo "Build complete. Run: source install/setup.bash"
