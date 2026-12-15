# 室内巡检避障机器车（ROS2 Nav2 + ESP32 + 香橙派）

> 15 天实作作品：**ESP32 差速底盘（编码器闭环 + 500ms 看门狗）→ 香橙派 Zero2 串口桥 → WSL2 ROS2 Humble（slam_toolbox 建图 / AMCL 定位 / Nav2 自主导航避障）**。
> 已完成实车建图、Nav2 自主导航与断链停车验证；YOLO 视觉感知可基于已验证的摄像头与现有 ROS2 链路扩展实现。

## 架构

```
笔记本 WSL2 Ubuntu 22.04 / ROS2 Humble                车身
  slam_toolbox · AMCL · Nav2 (NavFn + DWB) · RViz
      │  ▲
      │  └── /scan 10Hz(720束) + /odom 20Hz + TF(odom→base_footprint)
      │      经 WiFi 热点 RobotCar (10.42.0.1)
      └── /cmd_vel 20Hz ──────────────┐
                                       ▼
                     香橙派 Zero2 (Ubuntu 22.04 arm64 / ROS2 Humble)
                       robot_bridge.py：/dev/ttyUSB0 @ 921600
                       teleop_key.py：键盘遥控
                                       │ USB (CP2102)
                                       ▼
                     ESP32 DevKit V1 (30pin, ESP32-D0WD-V3)
                       ├─ TB6612FNG ── 左右 TT 编码电机 (1:48, 65mm 轮, 轮距 145mm)
                       ├─ 编码器 L 34/35  R 36/39 → 轮速 PI 闭环 + 里程计
                       ├─ UART2 222222 ── LD06 2D 激光雷达（GPIO16/17）
                       ├─ I2C OLED SSD1306 (SDA21/SCL22)
                       └─ 500ms 看门狗：收不到 C 指令即停车
  供电：2S 7.4V 电池 → TB6612 VM；充电宝 5V → 香橙派 USB-C → USB Hub → ESP32 / 摄像头
```

## 功能状态

| 模块 | 状态 | 说明 |
|---|---|---|
| ESP32 固件 `v3` | ✅ | 编码器闭环 PI、里程计、OLED 状态页、500ms 看门狗、雷达/里程计单串口复用透传 |
| 串口桥 `robot_bridge.py` v5 | ✅ | `/scan` 10Hz、`/odom` 20Hz、TF `odom→base_footprint`、`/cmd_vel` 20Hz（0.4s 超时归零）、多线程分离 + best-effort 发布 |
| 键盘遥控 `teleop_key.py` | ✅ | w/s/a/d/q/e/x/1/2/3/k，粘性指令 20Hz，30 秒无按键自动停车，启动等待桥订阅 |
| 实车建图 D1 | ✅ | slam_toolbox online async，地图 `maps/real_home/`，录像见仓库 demos |
| 实车导航 D2 | ✅ | AMCL + Nav2，2D Pose Estimate → Nav2 Goal，录像见仓库 demos |
| 断链停车 D3 | ✅ | 停发 `/cmd_vel` 0.4s 归零 + ESP32 500ms 看门狗，录像见仓库 demos |
| 仿真复现（WSL + Gazebo/TurtleBot3） | ✅ | `scripts/00~07.bat` + `scripts/wsl/*.sh` |
| YOLO 视觉感知 | 可扩展 | 摄像头已验收（UVC 640×480@18fps），可在现有 ROS2 链路实现 YOLO 目标检测与语义避障；本次未接入代码 |

## 硬件与接线

| 部件 | 型号 / 参数 |
|---|---|
| 主控 | ESP32 DevKit V1 30 针（CP2102，双核） |
| 驱动 | TB6612FNG：PWMA25/AIN1 26/AIN2 27，PWMB13/BIN1 32/BIN2 33，STBY23 |
| 电机 | TT 减速编码电机 ×2（1:48，65mm 轮，576 计数/圈，轮距 145mm） |
| 编码器 | 左 A/B=34/35，右 A/B=36/39（VCC 只接 3V3） |
| 雷达 | LD06（实测波特率 **222222**）：TX→GPIO16(RX2)，RX→GPIO17(TX2) |
| 显示 | 0.96" SSD1306 OLED：SDA21，SCL22 |
| 中继 | 香橙派 Zero2（H616/1GB，Ubuntu 22.04 arm64，ROS2 Humble） |
| 上位机 | 笔记本 WSL2 Ubuntu 22.04 + ROS2 Humble（slam_toolbox / nav2_bringup） |

> 安全约束：电机电流只走电池→TB6612 VM，绝不从 ESP32 5V 取电；编码器 VCC 仅 3V3；电源共地；香橙派必须 `sudo poweroff` 后断电。

## 仓库结构

```
firmware/esp32_robot/        ESP32 固件（PlatformIO：platformio.ini + src/main.cpp）
scripts/robot/               实车一键脚本（Windows .bat + WSL .sh + RViz/Nav2 配置）
scripts/ros2/                Pi 端节点：robot_bridge.py、teleop_key.py
scripts/*.bat, scripts/wsl/  仿真复现脚本（01~07 + 00 诊断）
scripts/serial_ctrl.py       Windows 串口调试工具
maps/real_home/              实车建图结果（real_home.pgm/.yaml）
maps/map_lab_1205/           仿真 Gazebo 地图
docs/项目技术记录.md          技术记录与踩坑总结
docs/机器人项目方案-SLAM避障YOLO.md  初始 15 天方案与排期（含 YOLO 视觉感知规划）
docs/portfolio/photos/       实物照片与演示视频
tools/orangepi-net/          香橙派刷机/网络/热点/验收辅助脚本（Pi 侧）
```

## 实车使用（离线，RobotCar 热点无外网）

**首次准备**
1. WSL2 开启镜像网络：`C:\Users\<你>\.wslconfig` 写 `[wsl2]` + `networkingMode=mirrored`，执行一次 `wsl --shutdown`。
2. 把 WSL 侧脚本复制到固定目录：`mkdir -p /root/robot_real && cp /mnt/d/项目/巡检避障机器车/scripts/robot/*.sh /root/robot_real/ && chmod +x /root/robot_real/*.sh`。
3. 香橙派端（工具在 `tools/orangepi-net/`）：配好开机静态 IP / 热点 `wifi_ap.sh`、ROS2 Humble + slam_toolbox/navigation2、`run_robot_bridge.sh` 放到 `/home/orangepi/`；桥节点和遥控脚本由脚本自动上传。
4. 把 `scripts/robot/laser_tf.txt` 最后一行的雷达安装偏移改为实测值（X 前为正、Y 左为正、Z 高度、YAW_DEG 逆时针为正）。

**日常流程（笔记本连上 RobotCar 热点后按顺序双击 `scripts/robot/` 里的 .bat）**

| 步骤 | 脚本 | 作用 |
|---|---|---|
| 0 | `00_check.bat` | ping 香橙派并列出 WSL 收到的 ROS2 话题 |
| 1 | `01_map_start.bat` | 校时+部署桥 → 启动 slam_toolbox + RViz；遥控走一圈建图（录 D1） |
| 2 | `02_map_save.bat` | 保存地图到 `maps/real_home/` 并关闭建图进程 |
| 3 | `03_nav_start.bat` | 加载地图 + Nav2 + RViz；2D Pose Estimate → Nav2 Goal（录 D2） |
| — | `teleop.bat` | 键盘遥控：`w/s/a/d` 前后左右、`q/e` 斜向、`x` 停、`1/2/3` 档位、`k` 退出 |
| — | `04_lidar_check.bat` | 雷达链路自检（`L` 命令统计 UART2 收到的 LD06 帧数，判断接线/供电） |

详细步骤见 `scripts/robot/离线操作步骤.txt`。脚本默认项目路径为 `D:\项目\巡检避障机器车`，换路径需同步改脚本内路径。

## 关键接口与参数

- **串口协议**（921600 8N1，按行）：下行 `C,<v_mm_s>,<w_mrad_s>`（20Hz）、`M,0|1`、`Z`、`P`、`B,1`（雷达+20 字节二进制里程计包复用透传）；上行正常模式 `O,x,y,th,v,w` 20Hz / `E,cntL,cntR` 5Hz，桥模式 `A5 5A 01 | x y th v w | crc8` 每 50ms 插入 LD06 字节流。
- **ROS2**：`/scan`（LaserScan，`laser` 帧）、`/odom`（`odom`→`base_footprint`）、`/cmd_vel`（Twist）；静态 TF `base_footprint→laser` 由 `laser_tf.txt` 生成。
- **Nav2 参数** `scripts/robot/real_nav2_params.yaml`：基于 Humble `nav2_bringup` 默认值，改 `robot_base_frame=base_footprint`、`robot_radius=0.16`、限速 0.18 m/s & 0.8 rad/s、AMCL `laser_max_range=12`、`use_sim_time=false`。
- **关键标定**：`COUNTS_PER_REV=576`、`TRACK_MM=145`、`WHEEL_D_MM=65`、`PWM_DEADBAND=20`、`MM_S_PER_PWM=4.3`、`CTRL_ACC=600`、`CMD_TIMEOUT_MS=500`。

## 仿真复现（可选）

环境同上（WSL2 + ROS2 Humble + Gazebo/TurtleBot3）。双击 `scripts/` 下 `01_gazebo → 02_teleop → 03_slam → 04_rviz → 05_save_map → 06_nav2` 即可复现建图与 Nav2 导航；`scripts/wsl/*.sh` 是对应 WSL 命令。

## 演示素材

### 实物照片

<table>
  <tr>
    <td width="33%"><img src="docs/portfolio/photos/01_整车45度.jpg" alt="整车45度"><br>整车 45°</td>
    <td width="33%"><img src="docs/portfolio/photos/02_顶部俯拍.jpg" alt="顶部俯拍"><br>顶部俯拍</td>
    <td width="33%"><img src="docs/portfolio/photos/03_车头特写.jpg" alt="车头特写"><br>车头特写</td>
  </tr>
  <tr>
    <td width="33%"><img src="docs/portfolio/photos/04_车底侧面.jpg" alt="车底侧面"><br>车底侧面</td>
    <td width="33%"><img src="docs/portfolio/photos/05_电控区特写.jpg" alt="电控区特写"><br>电控区特写</td>
    <td width="33%"><img src="docs/portfolio/photos/06_USB拓扑特写.jpg" alt="USB拓扑特写"><br>USB 拓扑特写</td>
  </tr>
</table>

### 演示视频

点击封面图打开视频：

<table>
  <tr>
    <td width="33%"><a href="docs/portfolio/demos/D1_实车建图.mp4"><img src="docs/portfolio/demos/covers/D1_cover.jpg" alt="D1 实车建图"></a><br><b>D1 实车建图</b>（155s）<br>slam_toolbox 建图 + 遥控走图</td>
    <td width="33%"><a href="docs/portfolio/demos/D2_实车导航避障.mp4"><img src="docs/portfolio/demos/covers/D2_cover.jpg" alt="D2 实车导航避障"></a><br><b>D2 实车导航避障</b>（180s）<br>AMCL + Nav2 自主导航</td>
    <td width="33%"><a href="docs/portfolio/demos/D3_断链停车.mp4"><img src="docs/portfolio/demos/covers/D3_cover.jpg" alt="D3 断链停车"></a><br><b>D3 断链停车</b>（186s）<br>断链 / 看门狗停车验证</td>
  </tr>
</table>

## 已知问题与后续

- **LD06 雷达链路曾出现无数据**：`04_lidar_check.bat` 自检返回 `L,0,0`（ESP32 UART2 收不到雷达字节），需检查雷达供电/转动及 TX→GPIO16 接线；D1/D2 素材在雷达正常时录制。
- `real_home` 地图外墙不够连续，重新建图可获得更干净的图。
- 后续可扩展：YOLO 视觉感知（摄像头已验收、ROS2 链路已就绪）、巡逻路线状态机。
