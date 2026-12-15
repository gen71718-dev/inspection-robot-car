@echo off
chcp 65001 >nul
set PI=orangepi@10.42.0.1

ping -n 1 -w 800 10.42.0.1 >nul 2>&1
if errorlevel 1 (
  echo [x] 连不上 10.42.0.1：请先让电脑连接 WiFi 热点 RobotCar
  exit /b 1
)

echo [0/2] 同步香橙派时钟[自动，无需输密码]
wsl.exe -d Ubuntu-22.04 -- bash /root/robot_real/time_sync.sh
if errorlevel 1 (
  echo [x] 校时失败，已停止：确认已连 RobotCar 热点、香橙派已开机
  exit /b 1
)

echo [1/2] 上传最新桥节点并重启[自动，无需输密码]
wsl.exe -d Ubuntu-22.04 -- bash /root/robot_real/deploy_bridge.sh
if errorlevel 1 (
  echo [x] 桥节点上传或启动失败
  exit /b 1
)
exit /b 0
