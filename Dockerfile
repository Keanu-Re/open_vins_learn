# ============================================================
# OpenVINS Docker 开发镜像 (ROS2 Humble)
# ============================================================
# 基于 ROS2 Humble Desktop 构建 OpenVINS 开发环境
# 包含 SSH/CLion 远程调试支持、X11 GUI 转发、NVIDIA GPU 加速
#
# 使用方式：
#   docker compose build
#   docker compose run --rm openvins
# ============================================================

FROM osrf/ros:humble-desktop

# ============================================================
# 第 1 层：系统级依赖安装
# ============================================================
RUN apt-get update && apt-get install -y --no-install-recommends \
    # 构建工具
    build-essential \
    cmake \
    g++ \
    gcc \
    gdb \
    clang \
    make \
    rsync \
    tar \
    # OpenVINS 核心依赖
    libeigen3-dev \
    libgoogle-glog-dev \
    libgflags-dev \
    libatlas-base-dev \
    libsuitesparse-dev \
    libceres-dev \
    libboost-all-dev \
    # OpenCV 开发头文件
    libopencv-dev \
    libopencv-contrib-dev \
    # 工具
    nano \
    git \
    && rm -rf /var/lib/apt/lists/*

# ============================================================
# 第 2 层：ROS2 Humble 额外依赖
# ============================================================
# 以下包已包含在 humble-desktop 中，无需额外安装：
#   rclcpp, cv_bridge, std_msgs, geometry_msgs,
#   sensor_msgs, nav_msgs
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-tf2-ros \
    ros-humble-tf2-geometry-msgs \
    ros-humble-image-transport \
    ros-humble-visualization-msgs \
    && rm -rf /var/lib/apt/lists/*

# ============================================================
# 第 3 层：Python 工具（用于 ov_eval 评估脚本）
# ============================================================
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-dev \
    python3-matplotlib \
    python3-numpy \
    python3-psutil \
    python3-tk \
    && rm -rf /var/lib/apt/lists/*

# ============================================================
# 第 4 层：SSH/CLion 远程调试支持
# ============================================================
RUN apt-get update && apt-get install -y --no-install-recommends \
    ssh \
    && rm -rf /var/lib/apt/lists/*

# 配置 SSH 服务器（用于 CLion 远程调试）
RUN mkdir /var/run/sshd && \
    echo 'LogLevel DEBUG2' >> /etc/ssh/sshd_config && \
    echo 'PermitRootLogin yes' >> /etc/ssh/sshd_config && \
    echo 'PasswordAuthentication yes' >> /etc/ssh/sshd_config && \
    echo 'Subsystem sftp /usr/lib/openssh/sftp-server' >> /etc/ssh/sshd_config

# 创建开发用户，密码为 "password"
RUN useradd -m user && \
    echo "user:password" | chpasswd && \
    usermod -s /bin/bash user && \
    usermod -aG sudo user

# ============================================================
# 第 5 层：工作空间与入口脚本
# ============================================================
RUN mkdir -p /home/user/ros2_ws/src

# 复制入口脚本并设置执行权限
COPY docker-entrypoint.sh /docker-entrypoint.sh
RUN chmod +x /docker-entrypoint.sh && \
    chown user:user /home/user/ros2_ws

# 设置工作目录
WORKDIR /home/user/ros2_ws

# 入口点：自动 source ROS2 环境
ENTRYPOINT ["/docker-entrypoint.sh"]

# 默认命令：启动 SSH 守护进程
CMD ["/usr/sbin/sshd", "-D", "-e"]
