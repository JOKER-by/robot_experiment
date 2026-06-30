FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    libgazebo11-dev \
    libopencv-dev \
    ros-noetic-cv-bridge \
    ros-noetic-gazebo-ros-control \
    ros-noetic-gazebo-ros-pkgs \
    ros-noetic-image-transport \
    ros-noetic-map-server \
    ros-noetic-navigation \
    ros-noetic-tf-conversions \
    ros-noetic-xacro \
    xvfb \
  && rm -rf /var/lib/apt/lists/*
