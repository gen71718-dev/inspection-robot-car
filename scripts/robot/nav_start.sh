#!/bin/bash
# 实车导航：静态 TF + 加载 real_home 地图 + Nav2 + RViz
source /opt/ros/humble/setup.bash
set -u
export MESA_GL_VERSION_OVERRIDE=3.3
PROJ="/mnt/d/项目/巡检避障机器车"
SCR="$PROJ/scripts/robot"
MAPSRC="$PROJ/maps/real_home"
MAPWSL="$HOME/robot_maps/real_home"
mkdir -p "$MAPWSL"
if [ ! -f "$MAPSRC/real_home.yaml" ]; then
  echo "找不到地图: $MAPSRC/real_home.yaml"
  echo "请先完成建图并运行 02_map_save.bat"
  exit 1
fi
cp -f "$MAPSRC/real_home.yaml" "$MAPSRC/real_home.pgm" "$MAPWSL/"
cp -f "$SCR/real_nav2_params.yaml" "$MAPWSL/real_nav2_params.yaml"

CFG="$SCR/laser_tf.txt"
read -r X Y Z YAW_DEG < <(grep -v '^#' "$CFG" | grep -v '^[[:space:]]*$' | head -1)
YAW_RAD=$(awk -v d="$YAW_DEG" 'BEGIN{printf "%.6f", d*3.14159265358979/180}')
echo "== 地图: $MAPWSL/real_home.yaml =="
echo "== 雷达安装 TF: x=$X y=$Y z=$Z yaw=${YAW_DEG}度 =="
echo "== 启动 Nav2 + RViz（Ctrl+C 退出）=="
ros2 run tf2_ros static_transform_publisher --x "$X" --y "$Y" --z "$Z" --roll 0 --pitch 0 --yaw "$YAW_RAD" --frame-id base_footprint --child-frame-id laser &
TF_PID=$!
rviz2 -d "$SCR/nav.rviz" --ros-args -p use_sim_time:=false &
RVIZ_PID=$!
trap 'kill $TF_PID $RVIZ_PID 2>/dev/null' EXIT
sleep 1
ros2 launch nav2_bringup bringup_launch.py \
  use_sim_time:=false \
  map:="$MAPWSL/real_home.yaml" \
  params_file:="$MAPWSL/real_nav2_params.yaml"
