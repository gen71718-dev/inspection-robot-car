#!/bin/bash
# 07 rqt 话题实时监视：不启动仿真节点，只开可视化界面
# 前提：01 Gazebo（建图时再加 02/03）已在运行，否则界面里没有话题
# 用法：双击 07_rqt.bat，在 Plugins 菜单里选：
#   Topics -> Topic Monitor      话题数值 / 频率 / 带宽
#   Introspection -> Node Graph  节点和话题连线图
#   Visualization -> Plot        数值曲线（如 /cmd_vel/linear/x）
source /opt/ros/humble/setup.bash
ros2 run rqt_gui rqt_gui
