#!/bin/bash
# 04 rviz 可视化（WSLg 下带 Mesa 兼容设置）
# 建图流程第 4 步：双击 04_rviz.bat
#   Fixed Frame 选 map；Add 添加 Map(/map)、LaserScan(/scan)、TF、RobotModel
source /opt/ros/humble/setup.bash
export MESA_GL_VERSION_OVERRIDE=3.3
rviz2 --ros-args -p use_sim_time:=True
