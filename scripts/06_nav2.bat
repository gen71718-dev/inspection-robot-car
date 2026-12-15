@echo off
chcp 936 >nul
title Nav2 导航
setlocal
rem ================= 使用流程（注释，不会执行） =================
rem  【建图流程】按顺序开窗口：
rem    01_gazebo.bat    第1步 Gazebo 世界（等窗口出现）
rem    02_teleop.bat    第2步 键盘遥控（点窗口后按键）
rem    03_slam.bat      第3步 slam_toolbox 建图（遥控走一圈）
rem    04_rviz.bat      第4步 rviz 看地图（Fixed Frame=map）
rem    05_save_map.bat  第5步 命名保存 -> maps\<名字>\
rem  【导航流程】先关 03 建图窗口，再：
rem    06_nav2.bat      本脚本：输入地图名，或把 maps\<名字>\<名字>.yaml 拖到 bat 上
rem                     rviz 里 2D Pose Estimate 给初始位姿，等粒子收敛
rem                     再用 Nav2 Goal 点目标点
rem  【排错】00_diag.bat 查 ROS 环境/话题/地图列表
rem  注意：03 建图和 06 导航不能同时开（会抢 map->odom 变换）
rem ==============================================================

set "MAPNAME="
rem 支持把 maps\<名字>\<名字>.yaml 直接拖到本 bat 上，自动取目录名当地图名
if not "%~1"=="" set "MAPNAME=%~n1"

echo ============================================
echo  06 加载地图 + Nav2 导航
echo ============================================
echo 导航流程第 1 步（共 4 步：06 启动 -^> 选图 -^> 2D Pose Estimate -^> Nav2 Goal）
echo 现有地图（maps 下的子目录）：
wsl.exe -d Ubuntu-22.04 -- bash -lc "cd /root/robot_maps && ls -d */"
echo.

if "%MAPNAME%"=="" set /p MAPNAME=输入地图名（回车默认 map_lab_1205）:
if "%MAPNAME%"=="" set "MAPNAME=map_lab_1205"

wsl.exe -d Ubuntu-22.04 -- bash -lc "test -f /root/robot_maps/%MAPNAME%/%MAPNAME%.yaml"
if errorlevel 1 (
    echo [错误] 地图不存在：maps\%MAPNAME%\%MAPNAME%.yaml
    echo        检查 D:\项目\巡检避障机器车\maps\%MAPNAME%\ 下是否有该文件。
    pause
    exit /b 1
)

echo.
echo 使用地图：maps\%MAPNAME%\%MAPNAME%.yaml
echo.
echo [提醒] 如果 03 建图窗口还开着，请先关掉它。
echo        建图和 Nav2 会抢 map-odom 变换，同时开会定位乱跳。
echo.
echo 10 秒后启动 Nav2（按 Ctrl+C 取消）...
timeout /t 10 >nul

wsl.exe -d Ubuntu-22.04 -- bash /root/robot_scripts/06_nav2.sh "%MAPNAME%"

echo.
echo Nav2 已退出。
pause
