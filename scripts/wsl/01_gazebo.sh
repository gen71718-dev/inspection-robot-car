#!/bin/bash
# 01 Gazebo 仿真世界 + TurtleBot3
# 建图流程第 1 步：双击 01_gazebo.bat，等 Gazebo 窗口出现
# 后续：02 遥控 -> 03 建图 -> 04 rviz 查看 -> 05 保存地图
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=burger
export GAZEBO_MODEL_PATH=/opt/ros/humble/share/turtlebot3_gazebo/models
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
