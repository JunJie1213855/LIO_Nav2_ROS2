# LIO_Nav2_ROS2 编译/运行环境镜像
# 构建:  docker build -t lio_nav2:humble .
# 编译:  docker run -it --network host -v "$PWD:/ws" \
#          -v /path/to/linux/deps:/opt/relocalization-deps:ro lio_nav2:humble \
#          bash -c "source /opt/ros/humble/setup.bash && cd /ws && ./scripts/build.sh"
FROM osrf/ros:humble-desktop-full

ENV DEBIAN_FRONTEND=noninteractive

# 基础工具 + 环境搭建.md 中列出的补装依赖 + Nav2/SLAM 相关 ROS 包
RUN apt-get update && apt-get install -y --no-install-recommends \
    git wget curl vim gnupg lsb-release software-properties-common \
    build-essential cmake ninja-build pkg-config \
    python3-pip python3-colcon-common-extensions python3-rosdep \
    libtbb-dev libboost-all-dev qtbase5-dev qtbase5-private-dev python3-tk \
    libeigen3-dev libflann-dev liblz4-dev libpcl-dev libomp-dev libglm-dev \
    ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox \
    ros-humble-cartographer ros-humble-cartographer-ros \
    ros-humble-octomap-server ros-humble-octomap-rviz-plugins \
    ros-humble-pointcloud-to-laserscan ros-humble-tf2-tools \
    ros-humble-pcl-ros ros-humble-pcl-conversions \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-rmw-cyclonedds-cpp \
    ros-humble-diagnostic-updater \
    ros-humble-gtsam ros-humble-tf-transformations \
    libapr1-dev libaprutil1-dev \
    ros-humble-ament-cmake-clang-format ros-humble-ament-cmake-clang-tidy \
    ros-humble-ament-cmake-black \
    tmux psmisc \
    && rm -rf /var/lib/apt/lists/*

# Mount an installed Linux prefix with ROBIN at this path.
ENV CMAKE_PREFIX_PATH=/opt/relocalization-deps
ENV LD_LIBRARY_PATH=/opt/relocalization-deps/lib:/opt/relocalization-deps/lib/x86_64-linux-gnu

WORKDIR /ws
