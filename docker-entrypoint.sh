#!/bin/bash
# ============================================================
# OpenVINS Docker 入口脚本
# 自动 source ROS2 Humble 环境和工作空间（如果已构建）
# ============================================================
set -e

# Source ROS2 Humble 基础环境
source /opt/ros/humble/setup.bash

# 如果工作空间已构建，则 source 其 install 环境
if [ -f "/home/user/ros2_ws/install/setup.bash" ]; then
    source "/home/user/ros2_ws/install/setup.bash"
fi

# 执行传入的命令
exec "$@"
