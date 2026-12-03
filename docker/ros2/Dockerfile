# ROS side: ROS 2 Jazzy (Ubuntu 24.04) + Nav2 + Gazebo Harmonic (via ros_gz) + RViz2.
FROM ros:jazzy-ros-base

ARG DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-navigation2 \
        ros-jazzy-nav2-bringup \
        ros-jazzy-ros-gz \
        ros-jazzy-topic-tools \
        ros-jazzy-rviz2 \
        ros-jazzy-interactive-markers \
        ros-jazzy-tf2-geometry-msgs \
        ros-jazzy-tf2-tools \
        ros-jazzy-diagnostic-updater \
        ros-jazzy-rqt-robot-monitor \
        ros-jazzy-rosbag2-storage-mcap \
        python3-colcon-common-extensions \
        python3-requests \
        python3-yaml \
        python3-pytest \
        python3-venv \
        curl \
    && rm -rf /var/lib/apt/lists/*

# The repository's ros2/ directory is mounted at /root/cnc_demo.
WORKDIR /root
CMD ["sleep", "infinity"]
