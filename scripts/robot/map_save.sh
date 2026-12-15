#!/bin/bash
# 保存实车地图：先存到 WSL 家目录（ASCII 路径），再复制到项目 maps\real_home\
source /opt/ros/humble/setup.bash
set -u
PROJ="/mnt/d/项目/巡检避障机器车"
OUTWSL="$HOME/robot_maps/real_home"
OUTPROJ="$PROJ/maps/real_home"
mkdir -p "$OUTWSL" "$OUTPROJ"
echo "== 正在保存地图（需要建图节点还在运行）=="
if ! timeout 30 ros2 run nav2_map_server map_saver_cli -f "$OUTWSL/real_home"; then
  echo "[x] 保存失败：确认建图窗口还开着、RViz 里有地图"
  exit 1
fi
if [ ! -f "$OUTWSL/real_home.pgm" ] || [ ! -f "$OUTWSL/real_home.yaml" ]; then
  echo "[x] 没有生成 real_home.pgm / real_home.yaml"
  exit 1
fi
cp -f "$OUTWSL/real_home.pgm" "$OUTWSL/real_home.yaml" "$OUTPROJ/"
echo "== 地图已保存到 =="
echo "  $OUTPROJ/real_home.yaml"
echo "  $OUTPROJ/real_home.pgm"
ls -lh "$OUTPROJ"
echo "== 关闭建图相关进程（slam_toolbox / RViz / 静态TF）=="
pkill -f '[s]lam_toolbox' 2>/dev/null
pkill -f '[s]tatic_transform_publisher' 2>/dev/null
pkill -f '[r]viz2' 2>/dev/null
echo "MAP_SAVE_DONE"
