#!/bin/bash
# 建图用 RViz：固定坐标系 map，显示地图 /map + 激光 /scan + TF
source /opt/ros/humble/setup.bash
export MESA_GL_VERSION_OVERRIDE=3.3
RVCFG="/mnt/d/项目/巡检避障机器车/scripts/robot/map.rviz"
exec rviz2 -d "$RVCFG" --ros-args -p use_sim_time:=false
