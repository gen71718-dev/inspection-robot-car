@echo off
chcp 65001 >nul
title Robot 03 Nav Start (D2)
cd /d "%~dp0"

if not exist "D:\项目\巡检避障机器车\maps\real_home\real_home.yaml" (
  echo [x] 找不到地图 maps\real_home\real_home.yaml
  echo     请先完成 01_map_start.bat / 02_map_save.bat
  pause
  exit /b 1
)

echo ============================================
echo  03 实车导航[D2]：桥节点 + Nav2 + RViz
echo ============================================
call bridge_up.bat
if errorlevel 1 (
  pause
  exit /b 1
)

echo.
echo [2/2] 启动 Nav2 + RViz 窗口[地图 real_home]...
start "Nav2导航" cmd /k wsl.exe -d Ubuntu-22.04 -- bash /root/robot_real/nav_start.sh

echo.
echo ============================================
echo  等约 10 秒 Nav2 起来后，在 RViz 里：
echo   1) 点工具栏 "2D Pose Estimate"，在地图上点出车位置和朝向
echo   2) 等蓝色粒子收敛、激光与墙体重合
echo   3) 开录屏[D2 自主导航避障]
echo   4) 点 "Nav2 Goal" 设目标点；中途可放纸箱演示绕障
echo ============================================
pause
