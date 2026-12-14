ARG BASE_IMAGE
FROM ${BASE_IMAGE}
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
USER root
RUN test -f /opt/ros/jazzy/setup.bash && . /etc/os-release && test "$VERSION_ID" = "24.04"
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions python3-setuptools python3-opencv python3-numpy \
    v4l-utils ros-jazzy-usb-cam ros-jazzy-cv-bridge ros-jazzy-vision-msgs \
    ros-jazzy-image-transport ros-jazzy-compressed-image-transport ros-jazzy-tf2-ros \
    ros-jazzy-rmw-fastrtps-cpp ros-jazzy-rosbag2-storage-mcap ros-jazzy-ros2bag \
    ros-jazzy-visualization-msgs ros-jazzy-rviz2 ros-jazzy-camera-calibration \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /opt/g9
COPY g9 /opt/g9/g9
ENV PYTHONPATH=/opt/g9
COPY ros2_ws/src /opt/g9/ros2_ws/src
RUN source /opt/ros/jazzy/setup.bash && cd ros2_ws && colcon build --symlink-install
COPY scripts /opt/g9/scripts
COPY config /opt/g9/config
COPY tests /opt/g9/tests
RUN chmod +x /opt/g9/scripts/*.sh
ENTRYPOINT ["/opt/g9/scripts/entrypoint.sh"]
CMD ["bash"]
