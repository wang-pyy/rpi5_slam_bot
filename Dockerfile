# Dockerfile for ROS 2 Humble SLAM on Raspberry Pi 5
# Hardware: RPLIDAR A1, BNO055 IMU, Yahboom Motor Driver

FROM ros:humble-ros-base

# Avoid interactive prompts during package installation
ENV DEBIAN_FRONTEND=noninteractive

# Install system dependencies
RUN apt-get update && apt-get install -y \
    # I2C development libraries
    libi2c-dev \
    i2c-tools \
    # Build tools
    build-essential \
    cmake \
    git \
    python3-pip \
    python3-colcon-common-extensions \
    # ROS 2 packages
    ros-humble-slam-toolbox \
    ros-humble-tf2-ros \
    ros-humble-tf2-geometry-msgs \
    ros-humble-robot-state-publisher \
    ros-humble-xacro \
    ros-humble-nav2-map-server \
    # Clean up
    && rm -rf /var/lib/apt/lists/*

# Create workspace
WORKDIR /ros2_ws

# Clone sllidar_ros2 (RPLIDAR driver for ROS 2)
RUN mkdir -p src && cd src && \
    git clone https://github.com/Slamtec/sllidar_ros2.git

# Copy robot_driver package
COPY src/robot_driver src/robot_driver

# Build the workspace
RUN . /opt/ros/humble/setup.sh && \
    colcon build --symlink-install

# Setup entrypoint
COPY ros_entrypoint.sh /ros_entrypoint.sh
RUN chmod +x /ros_entrypoint.sh

ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]
