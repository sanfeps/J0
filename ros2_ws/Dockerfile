FROM ros:humble

ENV DEBIAN_FRONTEND=noninteractive

# ROS2 packages
RUN apt-get update && apt-get install -y \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-controller-manager \
    ros-humble-hardware-interface \
    ros-humble-joint-state-broadcaster \
    ros-humble-imu-sensor-broadcaster \
    ros-humble-forward-command-controller \
    ros-humble-robot-state-publisher \
    ros-humble-joint-state-publisher \
    ros-humble-xacro \
    ros-humble-imu-filter-madgwick \
    ros-humble-robot-localization \
    ros-humble-tf2-ros \
    ros-humble-tf2-geometry-msgs \
    ros-humble-rviz2 \
    ros-humble-rqt \
    ros-humble-rqt-graph \
    ros-humble-rqt-topic \
    python3-colcon-common-extensions \
    python3-pip \
    cmake \
    build-essential \
    git \
    wget \
    && rm -rf /var/lib/apt/lists/*

# Install ONNX Runtime - detect architecture
ARG ONNXRUNTIME_VERSION=1.16.3
RUN ARCH=$(uname -m) && \
    if [ "$ARCH" = "x86_64" ]; then \
        ONNX_ARCH="x64"; \
    elif [ "$ARCH" = "aarch64" ]; then \
        ONNX_ARCH="aarch64"; \
    else \
        echo "Unsupported architecture: $ARCH"; exit 1; \
    fi && \
    wget -q https://github.com/microsoft/onnxruntime/releases/download/v${ONNXRUNTIME_VERSION}/onnxruntime-linux-${ONNX_ARCH}-${ONNXRUNTIME_VERSION}.tgz && \
    tar -xzf onnxruntime-linux-${ONNX_ARCH}-${ONNXRUNTIME_VERSION}.tgz && \
    mv onnxruntime-linux-${ONNX_ARCH}-${ONNXRUNTIME_VERSION} /opt/onnxruntime && \
    rm onnxruntime-linux-${ONNX_ARCH}-${ONNXRUNTIME_VERSION}.tgz

ENV ONNXRUNTIME_ROOT=/opt/onnxruntime
ENV LD_LIBRARY_PATH=/opt/onnxruntime/lib

WORKDIR /ws

COPY <<EOF /entrypoint.sh
#!/bin/bash
source /opt/ros/humble/setup.bash

# Auto-build if not built yet
if [ ! -f /ws/install/setup.bash ] && [ -d /ws/src ]; then
    echo "First run: building workspace..."
    cd /ws && colcon build --symlink-install
fi

if [ -f /ws/install/setup.bash ]; then
    source /ws/install/setup.bash
fi
exec "\$@"
EOF

RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
