#!/bin/bash
# 02 键盘遥控
# 建图流程第 2 步：双击 02_teleop.bat，先鼠标点一下窗口再按键
#   w/x 线速度 +-0.01 m/s，a/d 角速度 +-0.1 rad/s，s 停
# 建图速度建议：前进 0.10-0.15，转向 0.2-0.5
source /opt/ros/humble/setup.bash
# teleop_keyboard 启动时强依赖此变量，缺了会 KeyError: 'TURTLEBOT3_MODEL'
export TURTLEBOT3_MODEL=burger
ros2 run turtlebot3_teleop teleop_keyboard
