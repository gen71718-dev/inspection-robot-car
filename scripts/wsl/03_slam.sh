#!/bin/bash
# 03 slam_toolbox 在线建图
# 建图流程第 3 步：双击 03_slam.bat
# 前提：01 Gazebo、02 遥控已在运行
# 注意：03 建图和 06 导航不能同时开（会抢 map->odom 变换）
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=True
