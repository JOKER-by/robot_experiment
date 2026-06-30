# robot_experiment

本仓库整理自 `experiment/robot.zip`，保留机器人实验相关的核心代码与配置，排除了虚拟环境、构建产物、内嵌 Git 历史以及非核心大体积模型文件。

## 内容

- `wpr_simulation/`：ROS/Gazebo 仿真包，包含导航、SLAM、GO2 Robocup 场景、launch、world、URDF 和脚本。
- `wpb_home/`：WPB Home 机器人 ROS 包，包含 bringup、行为节点、Python 示例、远程控制和局部规划器。
- `unitree_ws/src/unitree_sdk2/`：Unitree SDK2 代码、头文件、GO2 示例和必要库文件。
- `unitree_ws/src/unitree_ros/`：Unitree ROS 接入核心包，并保留 `go2_description` 机器人描述。
- `docker/` 与 `run_video_demo.sh`：视频演示运行环境与启动脚本。

## 未提交内容

- `.venv/`、`.venv_unitree/` 等 Python 虚拟环境。
- `build/`、`devel/` 等 ROS/CMake 构建输出。
- 压缩包内各子项目自带的 `.git/` 历史。
- 非 GO2 机型的大体积 mesh/description 资源。
