cmake_minimum_required(VERSION 3.0.2)

# catkin 工作区顶层入口：替代 Linux 环境中的符号链接，便于在仓库中直接保存。
include($ENV{ROS_ROOT}/core/rosbuild/rosbuild.cmake)

rosbuild_init()

set(CMAKE_VERBOSE_MAKEFILE OFF)

# 递归发现并构建 src 下的 ROS 包。
rosbuild_add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR})
