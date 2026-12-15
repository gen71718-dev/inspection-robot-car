#!/bin/bash
set -x
apt-get update
DEBIAN_FRONTEND=noninteractive apt-get install -y python3-serial ros-humble-slam-toolbox ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-teleop-twist-keyboard
RC=$?
echo INSTALL_RC=$RC
echo DONE_NAV2_INSTALL
