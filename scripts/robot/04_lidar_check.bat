@echo off
chcp 65001 >nul
title Robot 04 Lidar Check
cd /d "%~dp0"

ping -n 1 -w 800 10.42.0.1 >nul 2>&1
if errorlevel 1 (
  echo [x] 连不上 10.42.0.1：请先把笔记本连到 RobotCar 热点
  pause
  exit /b 1
)

echo ============================================
echo  04 雷达链路检查[会短暂重启桥节点]
echo    同时看雷达是否在转；脚本会停桥 -> ESP32 自检 -> 重启桥
echo ============================================
wsl.exe -d Ubuntu-22.04 -- bash /root/robot_real/lidar_check.sh
echo.
echo 结束。结果可截图发我；之后正常按 01 或 03 使用。
pause
