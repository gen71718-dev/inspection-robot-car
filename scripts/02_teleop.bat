@echo off
chcp 936 >nul
title 遥控 - 先点这个窗口再按键
rem ================= 使用流程（注释，不会执行） =================
rem  【建图流程】按顺序开窗口：
rem    01_gazebo.bat    第1步 Gazebo 世界（等窗口出现）
rem    02_teleop.bat    第2步 键盘遥控（点窗口后按键）  <- 本脚本
rem    03_slam.bat      第3步 slam_toolbox 建图（遥控走一圈）
rem    04_rviz.bat      第4步 rviz 看地图（Fixed Frame=map）
rem    05_save_map.bat  第5步 命名保存 -> maps\<名字>\
rem  【导航流程】先关 03 建图窗口，再：
rem    06_nav2.bat      输入地图名，或把 maps\<名字>\<名字>.yaml 拖到 bat 上
rem                     rviz 里 2D Pose Estimate 给初始位姿，等粒子收敛
rem                     再用 Nav2 Goal 点目标点
rem  【排错】00_diag.bat 查 ROS 环境/话题/地图列表
rem  注意：03 建图和 06 导航不能同时开（会抢 map->odom 变换）
rem ==============================================================
echo ============================================
echo  02 键盘遥控
echo ============================================
echo 建图流程第 2 步。先鼠标点一下本窗口，再按键：
echo   w 加速前进   x 加速后退
echo   a 左转       d 右转
echo   s / 空格     停止
echo 每按一次：线速度 +-0.01 m/s，角速度 +-0.1 rad/s
echo 建图时建议：前进 0.10-0.15，转向 0.2-0.5
echo.
wsl.exe -d Ubuntu-22.04 -- bash /root/robot_scripts/02_teleop.sh
echo.
echo 遥控已退出。
pause
