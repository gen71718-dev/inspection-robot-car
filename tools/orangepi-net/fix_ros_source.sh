#!/bin/bash
set -x
F=/etc/apt/sources.list.d/ros2.sources
sed -i 's|URIs: http://packages.ros.org/ros2/ubuntu|URIs: http://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu|' "$F"
sed -i 's|^Types: deb deb-src|Types: deb|' "$F"
rm -f /etc/apt/sources.list.d/ros2.list
rm -f /usr/share/keyrings/ros-archive-keyring.gpg
head -4 "$F"
apt-get update
echo UPDATE_RC=$?
echo DONE_ROS_SOURCE_FIX
