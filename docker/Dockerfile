FROM osrf/ros:jazzy-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=jazzy

# Install SLAM (Cartographer + slam_toolbox), Nav2, EKF, rosbridge, and teleop
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-cartographer-ros \
      ros-jazzy-slam-toolbox \
      ros-jazzy-nav2-bringup \
      ros-jazzy-navigation2 \
      ros-jazzy-robot-localization \
      ros-jazzy-rosbridge-server \
      ros-jazzy-foxglove-bridge \
      ros-jazzy-plotjuggler-ros \
      ros-jazzy-rqt-tf-tree \
      ros-jazzy-rqt-plot \
      ros-jazzy-teleop-twist-keyboard \
      python3-yaml \
      python3-numpy \
      python3-matplotlib \
      curl \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
COPY ros2_ws /workspace/ros2_ws
COPY evaluation /workspace/evaluation
COPY scripts /workspace/scripts
COPY isaac_sim /workspace/isaac_sim
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh /workspace/scripts/*.sh

# Generate default SDF worlds + GT maps, then build the ROS 2 workspace
RUN bash -lc " \
      source /opt/ros/jazzy/setup.bash && \
      bash /workspace/scripts/generate_all_worlds.sh && \
      cd /workspace/ros2_ws && \
      colcon build --symlink-install \
    "

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
