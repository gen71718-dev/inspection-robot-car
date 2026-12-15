@echo off
chcp 65001 >nul
title Robot 01 Map Start (D1)
cd /d "%~dp0"

echo ============================================
echo  01 实车建图[D1]：桥节点 + slam_toolbox + RViz
echo ============================================
call bridge_up.bat
if errorlevel 1 (
  pause
  exit /b 1
)

echo.
echo [2/3] 启动 slam_toolbox + 雷达静态 TF 窗口...
start "SLAM建图" cmd /k wsl.exe -d Ubuntu-22.04 -- bash /root/robot_real/map_slam.sh
timeout /t 4 >nul
echo [3/3] 启动 RViz 地图窗口...
start "RViz建图" cmd /k wsl.exe -d Ubuntu-22.04 -- bash /root/robot_real/map_rviz.sh

echo.
echo ============================================
echo  开跑前先做 2 个验证[30 秒，别直接开走]：
echo   1) 左右只看坐标轴、不看屏幕左右[视角可旋转]：
echo      红轴=车头前方，绿轴=车左侧；纸箱放车头左前方，
echo      红点应在绿轴那一侧[红轴逆时针90度]；放右前方在另一侧
echo   2) 双击 teleop.bat，按 a 原地左转约 2 秒再按 x：
echo      RViz 里激光/墙应保持贴合同一份地图、不出现扇形重影
echo      若出现重影/扇形，立刻停手，截图发我
echo  另外确认本窗口上方有 robot_bridge v5 字样[新版桥已上线]
echo.
echo  验证通过后再开始建图：
echo   - 先开录屏[D1 建图，画面含 RViz + 实车]
echo   - teleop 按 1 档慢速开一圈[贴墙、稳、回起点]
echo   - 走完按 k 退出遥控，再双击 02_map_save.bat 保存地图
echo  若整体偏一个固定角度，改 laser_tf.txt 的 YAW_DEG 后重开 01
echo ============================================
pause
