#!/bin/bash
# 00 环境诊断：不启动任何节点
# 用法：排错时双击 00_diag.bat
#   查看 ROS 版本、关键包是否安装、当前话题、/scan 频率、/map 尺寸、现有地图目录
source /opt/ros/humble/setup.bash

echo "--- ROS 与关键包 ---"
echo "ROS_DISTRO=$ROS_DISTRO"
for p in turtlebot3_gazebo turtlebot3_teleop slam_toolbox nav2_map_server turtlebot3_navigation2; do
  if ros2 pkg prefix "$p" >/dev/null 2>&1; then echo "OK   $p"; else echo "MISS $p"; fi
done

echo
echo "--- 当前话题 ---"
ros2 topic list

echo
echo "--- /scan 频率（测 4 秒） ---"
timeout 4 ros2 topic hz /scan 2>&1 | tail -3
[ ${PIPESTATUS[0]} -eq 124 ] || true

echo
echo "--- /map 宽度（测 4 秒；无输出=没在发地图） ---"
timeout 4 ros2 topic echo /map --once --field info.width 2>&1

echo
echo "--- 项目 maps 目录（每个子目录一张地图） ---"
cd /root/robot_maps 2>/dev/null && ls -d */ 2>/dev/null
