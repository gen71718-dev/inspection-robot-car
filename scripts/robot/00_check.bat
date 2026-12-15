@echo off
chcp 65001 >nul
title Robot 00 Check
echo == 实车链路检查[断网也能跑]==

ping -n 1 -w 800 10.42.0.1 >nul 2>&1
if errorlevel 1 (
  echo [x] ping 10.42.0.1 失败：请先把电脑 WiFi 连到 RobotCar
  pause
  exit /b 1
)
echo [1/2] ping 10.42.0.1 成功[香橙派在线]

echo.
echo [2/2] 桥节点大概由 01_map_start.bat 启动；这里先看 WSL 能收到哪些 ROS 话题：
wsl.exe -d Ubuntu-22.04 -- bash -lc "source /opt/ros/humble/setup.bash; timeout 6 ros2 topic list 2>/dev/null | sort"
echo.
echo 如果上面看不到 /scan /odom /cmd_vel：
echo   1) 正常现象是还没起桥，双击 01_map_start.bat 后再看 RViz
echo   2) 若 01 窗口报错或 RViz 一直没激光：打开 PowerShell 运行 wsl --shutdown
echo      等 5 秒再双击 00_check.bat / 01_map_start.bat 重试
echo   3) 仍不行就切回手机热点，把本窗口截图发我
pause
