#!/bin/bash
# 06 加载地图 + Nav2 导航：参数 1 = 地图名（不含扩展名）
# 导航流程：
#   1. 先关掉 03_slam 建图窗口（必须关，否则和 Nav2 抢 TF）
#   2. 双击 06_nav2.bat，输入地图名（或把 yaml 拖到图标上）
#   3. rviz 里点 2D Pose Estimate（车位置+朝向），等粒子收敛
#   4. 点 Nav2 Goal 设目标点，车自动规划避障
# 注意：03 建图和 06 导航不能同时开
NAME="${1:-map_lab_1205}"
MAPFILE="/root/robot_maps/$NAME/$NAME.yaml"

if [ ! -f "$MAPFILE" ]; then
  echo "地图不存在: $MAPFILE"
  echo "（每个地图是 maps 下的一个子目录，目录名与 yaml 文件名相同）"
  exit 1
fi

source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=burger

echo "使用地图: $MAPFILE"
ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True map:="$MAPFILE"
