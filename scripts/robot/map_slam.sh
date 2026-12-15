#!/bin/bash
# 实车建图：发布雷达静态 TF + 启动 slam_toolbox（在 WSL 里跑，断网可用）
source /opt/ros/humble/setup.bash
set -u
PROJ="/mnt/d/项目/巡检避障机器车/scripts/robot"
CFG="$PROJ/laser_tf.txt"
if [ ! -f "$CFG" ]; then echo "找不到配置文件: $CFG"; exit 1; fi
read -r X Y Z YAW_DEG < <(grep -v '^#' "$CFG" | grep -v '^[[:space:]]*$' | head -1)
YAW_RAD=$(awk -v d="$YAW_DEG" 'BEGIN{printf "%.6f", d*3.14159265358979/180}')
echo "== 雷达安装 TF: x=$X y=$Y z=$Z yaw=${YAW_DEG}度 =="
echo "== 启动 slam_toolbox（等 /scan 和 /odom 数据，Ctrl+C 退出）=="
LOG="/mnt/d/项目/巡检避障机器车/logs/slam_last.log"
mkdir -p "$(dirname "$LOG")"
ros2 run tf2_ros static_transform_publisher --x "$X" --y "$Y" --z "$Z" --roll 0 --pitch 0 --yaw "$YAW_RAD" --frame-id base_footprint --child-frame-id laser &
TF_PID=$!
trap 'kill $TF_PID 2>/dev/null' EXIT
sleep 1
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false 2>&1 | tee "$LOG"
