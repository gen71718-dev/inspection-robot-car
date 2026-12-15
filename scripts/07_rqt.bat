@echo off
chcp 936 >nul
title rqt 话题监视
rem ================= 使用流程（注释，不会执行） =================
rem  【建图流程】按顺序开窗口：
rem    01_gazebo.bat    第1步 Gazebo 世界（等窗口出现）
rem    02_teleop.bat    第2步 键盘遥控（点窗口后按键）
rem    03_slam.bat      第3步 slam_toolbox 建图（遥控走一圈）
rem    04_rviz.bat      第4步 rviz 看地图（Fixed Frame=map）
rem    05_save_map.bat  第5步 命名保存 -> maps\<名字>\
rem  【导航流程】先关 03 建图窗口，再：
rem    06_nav2.bat      输入地图名，rviz 里给初始位姿 + Nav2 Goal
rem  【排错】00_diag.bat 查 ROS 环境/话题/地图列表
rem  【调试】本脚本 07_rqt 实时看话题（数值/频率/节点连线）
rem  注意：03 建图和 06 导航不能同时开（会抢 map->odom 变换）
rem ==============================================================
echo ============================================
echo  07 rqt 话题实时监视
echo ============================================
echo 先让 01 Gazebo 跑起来，再开本窗口；否则界面里没有话题。
echo 打开后 Plugins 菜单里选：
echo   Topics -^> Topic Monitor      话题数值 / 频率 / 带宽
echo   Introspection -^> Node Graph  节点和话题连线图
echo   Visualization -^> Plot        数值曲线（如 /cmd_vel/linear/x）
echo 常用话题：/cmd_vel /odom /scan /map /tf /plan
echo.
wsl.exe -d Ubuntu-22.04 -- bash /root/robot_scripts/07_rqt.sh
echo.
echo rqt 已退出。
pause
