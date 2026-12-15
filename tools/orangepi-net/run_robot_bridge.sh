#!/bin/bash
# Pi 上 /home/orangepi/run_robot_bridge.sh 的仓库副本
source /opt/ros/humble/setup.bash
exec python3 -u /home/orangepi/robot_bridge.py
