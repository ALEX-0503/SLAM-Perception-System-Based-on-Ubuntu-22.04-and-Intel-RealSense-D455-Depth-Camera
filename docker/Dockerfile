# ROS 2 Humble + realsense2_camera for repeatable dev (USB camera passed from host).
FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-realsense2-camera \
    ros-humble-realsense2-description \
    ros-humble-rtabmap-ros \
    python3-colcon-common-extensions \
    python3-argcomplete \
    usbutils \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
