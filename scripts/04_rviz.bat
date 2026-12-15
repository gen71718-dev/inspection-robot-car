@echo off
chcp 936 >nul
title rviz 可视化
rem ================= 使用流程（注释，不会执行） =================
rem  【建图流程】按顺序开窗口：
rem    01_gazebo.bat    第1步 Gazebo 世界（等窗口出现）
rem    02_teleop.bat    第2步 键盘遥控（点窗口后按键）
rem    03_slam.bat      第3步 slam_toolbox 建图（遥控走一圈）
rem    04_rviz.bat      第4步 rviz 看地图（Fixed Frame=map）  <- 本脚本
rem    05_save_map.bat  第5步 命名保存 -> maps\<名字>\
rem  【导航流程】先关 03 建图窗口，再：
rem    06_nav2.bat      输入地图名，或把 maps\<名字>\<名字>.yaml 拖到 bat 上
rem                     rviz 里 2D Pose Estimate 给初始位姿，等粒子收敛
rem                     再用 Nav2 Goal 点目标点
rem  【排错】00_diag.bat 查 ROS 环境/话题/地图列表
rem  注意：03 建图和 06 导航不能同时开（会抢 map->odom 变换）
rem ==============================================================
echo ============================================
echo  04 rviz 建图可视化
echo ============================================
echo 建图流程第 4 步。打开后操作：
echo   1) 左侧 Fixed Frame 选 map
echo   2) 左下 Add 添加：Map(/map)、LaserScan(/scan)、TF、RobotModel
echo   3) 滚轮缩放，左键拖动旋转视角
echo 颜色：浅灰=未知  白=可通行  黑=障碍  红线=轨迹
echo.
wsl.exe -d Ubuntu-22.04 -- bash /root/robot_scripts/04_rviz.sh
echo.
echo rviz 已退出。
pause
