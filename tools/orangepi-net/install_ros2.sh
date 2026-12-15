#!/bin/bash
set -x
apt-get update
DEBIAN_FRONTEND=noninteractive apt-get install -y ros-humble-ros-base python3-colcon-common-extensions
RC=$?
grep -q 'source /opt/ros/humble/setup.bash' /home/orangepi/.bashrc || echo 'source /opt/ros/humble/setup.bash' >> /home/orangepi/.bashrc
chown orangepi:orangepi /home/orangepi/.bashrc
echo INSTALL_RC=$RC
echo DONE_ROS2_INSTALL
