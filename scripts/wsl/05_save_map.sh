#!/bin/bash
# 05 保存地图：参数 1 = 地图名（不含扩展名）
# 建图流程第 5 步：双击 05_save_map.bat，输入名字如 map_1206_lab
# 前提：03 建图仍在运行、地图已扫完
# 结果：maps\<名字>\<名字>.pgm + .yaml（成对同名）
source /opt/ros/humble/setup.bash

NAME="${1:-map}"
echo "保存为 /root/$NAME.pgm / /root/$NAME.yaml ..."

ros2 run nav2_map_server map_saver_cli -f "/root/$NAME" || {
  echo "保存失败：确认 03 建图仍在运行、/map 正在发布"
  exit 1
}

sed -i "s#^image:.*#image: $NAME.pgm#" "/root/$NAME.yaml"
mkdir -p "/root/robot_maps/$NAME"
cp "/root/$NAME.pgm" "/root/$NAME.yaml" "/root/robot_maps/$NAME/"

echo "=== 已复制到项目 maps 目录 ==="
ls -l "/root/robot_maps/$NAME/"
