@echo off
chcp 65001 >nul
title Robot 02 Map Save
echo == 02 保存地图[建图窗口先不要关]==
wsl.exe -d Ubuntu-22.04 -- bash /root/robot_real/map_save.sh
if errorlevel 1 (
  echo [x] 保存失败：看上面的报错，确认 SLAM 窗口还开着
  pause
  exit /b 1
)
echo.
echo 地图已复制到 D:\项目\巡检避障机器车\maps\real_home\
echo 下一步：双击 03_nav_start.bat 启动导航[D2]
echo 建图用的 SLAM / RViz 窗口可以关掉了
pause
