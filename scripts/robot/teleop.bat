@echo off
chcp 65001 >nul
setlocal
set SSHOPT=-o ConnectTimeout=6 -o ServerAliveInterval=2 -o ServerAliveCountMax=3
title 巡检车遥控

echo == 巡检车遥控 ==
ping -n 1 -w 800 10.42.0.1 >nul 2>&1
if not errorlevel 1 (
  set PI=orangepi@10.42.0.1
  goto found
)
ping -n 1 -w 800 192.168.137.50 >nul 2>&1
if not errorlevel 1 (
  set PI=orangepi@192.168.137.50
  goto found
)
echo [x] 两个地址都连不上：请连 RobotCar 热点或插网线
pause
exit /b 1

:found
echo 目标 %PI%
echo [1/2] 上传最新遥控脚本 + 清残留 + 桥节点检查[自动，无需输密码]
wsl.exe -d Ubuntu-22.04 -- bash /root/robot_real/deploy_teleop.sh
if errorlevel 1 (
  pause
  exit /b 1
)

echo [2/2] 遥控：w/s 前后  a/d 左右  q/e 斜向  1/2/3 慢中快  x 停  k 退出
ssh %SSHOPT% -t %PI% "bash -lc 'source /opt/ros/humble/setup.bash && exec python3 -u /home/orangepi/teleop_key.py'"

echo 遥控已退出
pause
