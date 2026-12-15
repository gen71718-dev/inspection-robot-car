# 基于 YOLO 的最小移动机器人项目方案

> 目标：半个月（15 天）做出 SLAM + 避障 + YOLO 感知的可运行机器人，可选加语音对话；
> 用作求职"具身智能机器人方向实习"的作品项目。
> 选定方案：**方案三 —— 车端轻中继（香橙派 Zero2）+ 笔记本远程算力（offboard compute）**。
> 车端只做执行与采集，SLAM / Nav2 / YOLO 跑在桌面笔记本，通过 WiFi 交互。
> 版本：2026-12-04 实购版。香橙派 Zero2（H616/1G/¥135）替换树莓派 Pi Zero 2W；供电改 2S 7.4V。
> 2026-12-05 更新：D1–D2 完成（WSL2 + ROS2 Humble + Gazebo 仿真建图 + 地图保存 + Nav2 自动导航），实操命令见第 10 节。

---

## 0. 基础概念速览

### SLAM
- 全称 Simultaneous Localization and Mapping，同时定位与建图。
- 解决的问题：机器人没有地图、没有 GPS，还要"边走边画地图、同时知道自己在地图哪里"。
- 方法：传感器（激光/相机/IMU/轮速）每帧观测，与上一帧比对推算位移，同时更新地图和位姿，循环收敛。
- 输出：一张地图 + 一条轨迹。
- 常见算法：激光 Gmapping / Cartographer / SLAM Toolbox；视觉 ORB-SLAM。

### 避障
- 不需要全局地图，只要知道"眼前有没有东西、多远"。
- 分两层：
  - 局部避障（反应式，毫秒级）：DWA、VFH、人工势场——只管别撞。
  - 全局路径（地图上规划）：A*、Dijkstra——决定去哪、怎么走。
- 两者关系：SLAM 负责"认路"，避障负责"刹车和躲闪"；避障常借用 SLAM 地图做全局规划，但没有地图也能单独工作。

### 对比

| | SLAM | 避障 |
|---|---|---|
| 回答什么问题 | 我在哪、周围长什么样 | 现在这一步别撞 |
| 需要地图吗 | 边造边用 | 不需要，只要有距离 |
| 时间尺度 | 慢（秒级更新） | 快（毫秒级反应） |
| 谁依赖谁 | 独立 | 常借地图做全局规划，无地图也能跑 |

---

## 1. 技术栈与技能对应

### 1.1 整体技术分层

| 层 | 技术 | 作用 |
|---|---|---|
| 传感器 | 2D/3D 激光雷达、深度相机/双目、IMU、轮速计、RTK | 测距离、姿态、里程 |
| 中间件 | ROS / ROS2（话题、TF 坐标树、rviz） | 模块间数据总线 |
| 感知 | PCL 点云、OpenCV、深度学习（YOLO） | 把原始数据变成"哪有障碍/是什么" |
| 定位建图 | Gmapping / Cartographer / SLAM Toolbox / ORB-SLAM；EKF / 图优化(g2o、Ceres) | 输出地图 + 位姿 |
| 规划 | 全局 A*/Dijkstra；局部 DWA/TEB/VFH/人工势场 | 出行车路线并实时躲障 |
| 控制 | PID、MPC、Pure Pursuit | 把"往哪走"变成轮速 |
| 语言 | C++（实时部分）+ Python（算法/上层） | — |

### 1.2 与已有技能的对映

| 已有技能 | 在机器人中的位置 | 迁移度 |
|---|---|---|
| Python | ROS2 节点、算法脚本、数据处理 | 高，直接可用 |
| YOLO11 / ultralytics | 感知层：识别人/车/叉车等动态障碍 | 高，换个输入源即可 |
| OpenCV | 相机标定、图像预处理、视觉里程计底层 | 较高 |
| 标注（X-AnyLabeling / 实例分割） | 训练机器人视角的障碍物模型 | 高，流程一样 |
| 多进程流水线（factory_guard 经验） | 采集→推理→规则→输出的实时流水线 | 较高，架构经验可复用 |
| 目标跟踪（ByteTrack 类） | 动态障碍跟踪、行人轨迹预测 | 较高 |
| 规则引擎 / 告警逻辑 | 避障的距离阈值→减速/停车/绕行 | 较高，概念同构 |
| 前后端（React/Vue + 后端） | 监控后台、地图可视化、远程遥控界面 | 一般，做上层产品有用 |
| Scrapy / DrissionPage | 基本用不上 | 无关 |

### 1.3 需要补的（按上手难度）

1. **ROS2**——机器人"操作系统"，话题/TF/launch。唯一必须先学的地基，Python 版（rclpy）约两周可跑通。
2. **激光 SLAM 调包**——会用 Cartographer/SLAM Toolbox + 调参即可，不推公式。
3. **C++ 阅读能力**——成熟包（DWA、TEB、点云）多是 C++，要能看懂并改参数。
4. **坐标变换 / 标定（TF、手眼标定）**——工程上最易卡人的经验活。
5. **控制（PID/MPC）**——只做感知+避障可不碰；做整机才需要。

**结论**：感知侧（YOLO + OpenCV + 标注 + 跟踪 + 多进程）几乎可整块搬过来，缺的是 ROS2 这个"胶水"和 C++ 阅读能力；避障决策本质是规则引擎；SLAM 是全新但入门阶段"调包调参"即可。

---

## 2. 项目题材

推荐 **"室内自主巡检 / 接待机器人"**，不做纯跟随车。

| 题材 | 体现能力 | 15 天可行性 | 具身智能含金量 |
|---|---|---|---|
| 巡检+接待（推荐） | SLAM+Nav2+YOLO+语音，感知→决策→行动闭环 | 高 | 高 |
| 目标跟随 | 只有感知+控制，SLAM 用不上 | 高 | 中 |
| 语音导航"去客厅" | 语言指令→地图目标点，最"具身" | 中 | 高（加餐） |
| 机械臂抓取 | 感知+操作 | 低（预算/时间都超） | 较高 |

**故事线**：建图 → 预设路线自主巡逻 → 激光避障 → YOLO 发现人 → 减速/停下 → 打招呼或接受语音提问 →（加餐）说"去客厅"自动导航过去。

---

## 3. 系统架构（方案三：远程算力 + 车端兜底）

```
┌──────────── 桌面/笔记本：offboard compute（ROS2 全量节点） ────────────┐
│  slam_toolbox + AMCL + Nav2(DWB) + YOLO11n + 行为状态机 + rviz2        │
└──────────────┬────────────────────────────────────────▲────────────────┘
               │ /scan(数 KB) + MJPG 视频(1–3 Mbps)       │ /cmd_vel (10–20Hz)
               │ 上行：WiFi                                │ 下行：WiFi
┌──────────────▼────────────────────────────────────────┴────────────────┐
│  车端中继  香橙派 Zero2（H616 / 1G，Ubuntu 22.04 + ROS2 Humble）        │
│  USB-A 口 → USB3.0 有源 7 口 Hub（带备用电源口）                          │
│            → LD06 雷达 / USB 摄像头 / ESP32 串口                         │
│  雷达驱动 → /scan 转发；摄像头 → MJPG 转发；cmd_vel → 串口               │
├────────────────────────────────────────────────────────────────────────┤
│  ESP32：电机 PWM + 编码器 + 看门狗（>500ms 无 cmd_vel 立即刹车）        │
│  差速底盘 + 2D 雷达 + USB 摄像头 + 2S 7.4V 电池                          │
└────────────────────────────────────────────────────────────────────────┘
```

**数据链路（一句话）**：雷达和摄像头插在车端的香橙派 Zero2 上（经有源 Hub）→ WiFi 把 `/scan` 和压缩视频发到桌面笔记本 → 笔记本跑 slam_toolbox/Nav2/YOLO → `/cmd_vel` 经 WiFi 回传到车端 → ESP32 驱动电机；ESP32 本地看门狗保证断网即停。

**为什么这样分层**：
- 15 天内算法迭代最快，YOLO 用笔记本算力可达 30+ FPS。
- 车端只留"搬运 + 执行 + 兜底"，用最便宜的硬件。
- ROS2 是分布式架构，节点放车上还是桌面不影响代码，后续可整体迁移到边缘设备。

---

## 4. 关键取舍

| 决策 | 选它 | 理由 |
|---|---|---|
| 仿真 vs 实车 | 先仿真后实车 | 前 2 天 Gazebo/TurtleBot3 调通 Nav2，实车只换驱动，省一半 debug |
| 激光 vs 视觉 SLAM | 2D 激光 slam_toolbox | 官方包、稳定、调参少；视觉 SLAM 15 天风险大 |
| 避障自己写 vs Nav2 | 用 Nav2 (DWB) | 工业标准，面试认可；自己写 DWA 是负分 |
| 单目测距 | 雷达扇区判距 + YOLO 判"是什么" | 单目 bbox 估距误差大，用雷达补测距 |
| 算力位置 | **远程算力（offboard）+ 车端看门狗** | 笔记本不上车，车轻、便宜、迭代快；断网自动停车兜底 |
| 车端主控 | ESP32 + 香橙派 Zero2 | ESP32 做实时电机闭环；香橙派做 USB Host 与 WiFi 中继（1G 内存足够跑驱动+转发） |

---

## 5. 方案三与采购预算（香橙派 Zero2 实购版）

**选定方案三**：车端用**香橙派 Zero2（H616 / 1G / 千兆网口）**负责雷达、摄像头采集与 WiFi 转发；桌面笔记本承担 SLAM、Nav2 和 YOLO；ESP32 负责电机闭环和断网停车。笔记本已有，算力成本 ¥0。

**为什么换香橙派 Zero2**：闲鱼 Pi Zero 2W 被炒到 ¥397–499（官方价 ¥160–200）；香橙派 Zero2 1G 实付 ¥135，内存 1G（> Pi Zero 2W 的 512M），还多一个千兆网口（调试可插网线）。代价：系统要自己刷官方 Ubuntu 22.04 + 装 ROS2 Humble arm64，教程少，预计比树莓派多花 2–4 小时。

### 5.1 已购清单（2026-12-04，实付以订单为准）

**采购状态：必需硬件已全部下单，等待收货。**

| 类别 | 物品 | 规格 | 单价 |
|---|---|---|---|
| 动力 | 差速底盘套件 | 双层亚克力 + 65mm 轮 | ≈¥17–26 |
| 动力 | TT 电机（AB 相磁编码） | 6P 接口：GND/A/B/VCC/M+/M− | ≈¥31/个 ×2 |
| 动力 | 电机驱动 | TB6612FNG | ≈¥15 |
| 动力 | 电池 + 充电器 | 2S 7.4V 2000mAh + 8.4V 2A 充 | ¥78 |
| 动力 | 降压模块 | XL4015 5A 可调 | ≈¥17 |
| 动力 | DC 母座 | DC-099 | ≈¥9 |
| 传感 | 2D 激光雷达 | LD06 + USB 转接板 | ≈¥138 |
| 传感 | USB 摄像头 | 100 万像素模组（UVC，到货需验 MJPEG） | ¥18 |
| 中继 | 香橙派 Zero2 | H616 / 1G / 自带 WiFi 天线 | ¥135 |
| 中继 | microSD 卡 | 32G A1 | ¥23 |
| 中继 | micro HDMI 转 HDMI 线 | 1m，A 转 D | ¥9.5 |
| 中继 | USB3.0 有源 Hub | 7 口 + 备用电源口 | ≈¥30 |
| 控制 | ESP32 DevKit | CP2102 | ≈¥40 |
| 控制 | 杜邦线 | 母对母 / 公对公 | ≈¥8 |
| 控制 | PH2.0 6P 电机线 | 编码器接线 | ≈¥16 |
| **合计** | | | **≈¥620–680** |

> 已作废：micro-USB OTG 转接头（那是 Pi Zero 2W 专用，香橙派用 USB-C 供电 + USB-A 主机口，用不上）。

### 5.2 可选补件（不影响开工，可等需要时再买）

| 物品 | 规格 | 价格 | 说明 |
|---|---|---|---|
| 万用表（暂缓） | 数字表即可；或只买 ¥5–8 的 DC 两线电压表头 | ¥0–40 | 唯一硬需求是"确认 XL4015 输出 5.1V"：模块带屏可直接看；没屏就用表头并在输出端，或借表。不可盲接 |
| 扎带 | 一小包 | ¥3–5 | 雷达和电池各加一根防振；五金店随时能补 |
| TF 读卡器 | USB 2.0/3.0 | ¥8–15 | 仅当笔记本没有 SD 口时买 |

> 固定方式已定：香橙派 / Hub / ESP32 用双面胶 + 底盘铜柱；雷达、电池用双面胶 + 扎带。整机预计 **≈¥620–720**，比原估 ¥950 省 ¥230 左右。

### 5.3 可选加购 / 升级（第一版不做，不影响主线）

| 物品 | 价格 | 用途 |
|---|---|---|
| 雷达支架 / 延长线 | ¥10–20 | 雷达抬高，减少地面噪声 |
| 备用电池组 | ¥60–80 | 连续调试轮换 |
| 5V 小风扇 | ¥10 | 香橙派夏天降频时加 |
| 换 520 / 37GB 载重底盘 + 大电流驱动 | +¥250–500 | 可带 5–10kg，为将来上车算力留余地 |
| 树莓派 5 8G 上车 | +¥700–900 | 真机载计算，YOLO 8–12 FPS |
| Pi5 + AI HAT+（Hailo-8L） | +¥1200–1500 | 机载 YOLO 30+ FPS |
| 深度相机（奥比中光 Astra） | +¥600 | 升级 3D 测距 |

### 5.4 选购 / 装配避坑（已按香橙派更新）

1. **摄像头**：必须免驱 UVC 且支持 MJPG；YUY2 720p 香橙派 CPU 扛不住转发。
2. **香橙派只有 1 个 USB-A 主机口**：雷达 + 摄像头 + ESP32 三个设备必须经**带备用电源口的 USB-A Hub**（已买）。¥5 的没电源口的 Hub 会随机掉设备。
3. **香橙派供电**：USB-C 或 40pin 的 5V/GND 排针都可以；先把 XL4015 空载调到 **5.1V**，再接板子。
4. **不要再用 micro-USB OTG 转接头**：那是 Pi Zero 2W 的方案，香橙派用不上。
5. **电池 2S 7.4V**：TT 电机额定 3–6V，7.4V 经 TB6612 VM 直供可以；不要上 3S 12V，会过热。
6. **降压按峰值选**：香橙派 ≈1A + 雷达 0.25A + 摄像头 0.3A + ESP32 0.2A ≈ 1.8A，XL4015（5A）足够。
7. **供电分离 + 共地**：电机走 7.4V 直供，香橙派/Hub/雷达/ESP32 走降压 5V，两者共地；别让电机电流穿过板子。
8. **ESP32 备一块**：烧录失败或炸管时有备件。

### 5.5 到货验证顺序（先单测再装车）

1. 电池空载电压 7.0–8.4V，8.4V 充电器能正常停充。
2. 雷达先插笔记本：识别 `/dev/ttyUSB0`，10Hz 点云正常。
3. 香橙派：刷官方 Ubuntu 22.04 arm64 → 装 ROS2 Humble → 接有源 Hub，确认雷达/摄像头/ESP32 三个设备同时在线不掉线。
4. 用万用表 / 电压表头 / 模块自带屏确认 XL4015 输出 5.1V 后，再接香橙派和 Hub 的备用电源口。
5. ESP32 串口回环通 → 单测看门狗（断 WiFi 0.5s 内必须停车）。
6. 以上全过再装车联调。

> 采购节奏：D1–2 等货期间先做 Gazebo 仿真，不浪费排期。

### 对话加餐成本：¥0
- LLM：本地 Ollama 跑 Qwen2.5-3B，或用现有智谱 GLM 免费额度
- 语音识别：FunASR / whisper.cpp
- 语音合成：edge-tts（免费）

---

## 6. 工程兜底（方案三必须做，成本 ¥0）

| 措施 | 做法 | 作用 |
|---|---|---|
| 失联停车 | ESP32 看门狗：超过 500ms 未收到 `/cmd_vel` 立即刹车 | WiFi 断连不失控 |
| 数据超时保护 | 笔记本侧 `/scan` 超时 → Nav2 停止下发新指令 | 传感器掉线不盲走 |
| 带宽控制 | 雷达原始数据直传（几 KB/帧）；视频压到 MJPG 720p/15fps | 1–3 Mbps 足够，不挤占控制链路 |
| 延迟实测 | 记录 WiFi RTT、丢包率，写进 README | 用数字证明架构可用 |
| 网络固定 | 路由器固定信道与 IP，避免 DHCP 变动 | 减少联调故障 |

---

## 7. 15 天排期

| 天 | 任务 | 产出 |
|---|---|---|
| D1–2 | Ubuntu 22.04 + ROS2 Humble；TurtleBot3 仿真跑通 SLAM+Nav2 | 仿真建图视频 |
| D3 | 底盘装配、ESP32 串口协议 + 看门狗、`/cmd_vel`↔`/odom` | 车能动、断网能停 |
| D4 | 香橙派 Zero2 中继：刷 Ubuntu 22.04 arm64 + ROS2 Humble；雷达驱动 + 视频转发 + WiFi 转发 | 桌面能收到 `/scan` 和视频 |
| D5–6 | 实车 slam_toolbox 建图 + AMCL 定位 + Nav2 避障调参 | 自家地图 + 避障视频 |
| D7–9 | YOLO 节点 + 语义代价层/减速规则 + rviz 可视化 | 遇人停车演示 |
| D10–11 | 场景联调：巡逻路线 + 检测→停靠 | 完整闭环 demo |
| D12 | （加餐）语音 ASR + LLM + TTS | 一问一答视频 |
| D13–14 | 录 demo、写 README、整理指标 | 求职作品 |
| D15 | buffer / 补漏 | — |

**最大风险**：WiFi 稳定性、串口权限、里程计标定、香橙派装系统。对策：D1–2 先用仿真验证上层逻辑；D3 先做看门狗；D4 单独把中继链路调通再做 SLAM；香橙派装 ROS2 卡住超过一天就退回"雷达驱动 + 串口转发"最小集。

---

## 8. 求职交付物与面试表述

### 交付物
1. **架构图 + README**：分层图 + 每层选型理由 + 放弃的方案
2. **2–3 分钟 demo 视频**：建图 → 巡逻 → 遇人停车 → 对话
3. **量化指标**：建图闭环误差(m)、避障成功率、YOLO mAP@0.5 / FPS、端到端延迟、丢包率
4. **GitHub 分层目录**：`bringup / slam / nav / perception / behavior / dialogue`
5. **一句话自我定位**："做了感知-决策-行动闭环的移动机器人"，比"我调过 SLAM"有力

### 面试话术（方案三）
> "我采用的是 offboard compute 架构：车端（香橙派 Zero2 + ESP32）只做执行和传感器采集，SLAM、Nav2 和 YOLO 跑在外部工作站，通过 WiFi 交互。这样在 15 天周期内保证了算法迭代速度和 YOLO 帧率。代价是引入了 50–150ms 网络延迟和断连风险，所以我在 ESP32 固件里做了 500ms 无指令自动停车，并实测了延迟和丢包率。后续如果把节点迁移到车端边缘设备，ROS2 是分布式架构，节点位置不影响代码，可以直接平移。"

### 表述红线
- **不要把方案三说成"边缘部署 / 嵌入式推理"**——算力不在车上，如实说远程算力，诚信第一。
- 主动讲代价（延迟、断连、带宽）+ 兜底措施（看门狗、超时保护），这是加分点。
- 具身智能领域 offboard 是常态：很多 VLA 研究把大模型推理放在外部 GPU 服务器，本体只做采集和执行，架构思路一致。

---

## 9. 执行状态与下一步

### 当前状态（2026-12-05）

- [x] 方案定稿：offboard compute，香橙派 Zero2 中继 + ESP32 执行
- [x] 硬件采购完成（2026-12-04）：全部必需件已下单，实付 ≈¥620–680（见 5.1），等收货
- [ ] 到货验收：电池/雷达/摄像头 MJPG/香橙派开机/ESP32 看门狗（见 5.5）
- [x] **D1–2 完成（2026-12-05）**：WSL2 + Ubuntu 22.04 + ROS2 Humble + Gazebo 仿真；键盘遥控 → slam_toolbox 建图 → 地图保存 → Nav2（AMCL + 规划 + 控制）自动导航到目标点，全程无恢复行为
  - 产出：`~/map.pgm` + `~/map.yaml`（128×103 格 @ 0.05 m/格，约 6.4×5.15 m 房间）、建图截图、导航运行截图
  - 环境细节与踩坑见第 10 节
- [ ] D3：ESP32 串口协议 + 看门狗
- [ ] D4：香橙派中继链路

> 5.2 只剩可选项（万用表暂缓、扎带、读卡器），不阻塞开工。

### 立即开始（D3，等硬件到货期间可先写代码）

**D3 目标**：底盘能动、断网能停。

1. ESP32 固件：串口协议（`v,ω` 下行 / `odom` 上行）+ TB6612 电机 PWM + AB 相编码器计数 + **500ms 看门狗**（超时立即 PWM=0）。
2. 上位机节点：`/cmd_vel` → 串口下发；串口上报 → `/odom` + `odom→base_footprint` TF。
3. 验收：键盘遥控真车前进/后退/转向；拔掉 WiFi，0.5 s 内必须停车。

### 后续细化方向

- 底盘 + ESP32 串口协议设计（cmd_vel 下发 / odom 上报格式 / 看门狗）
- 香橙派中继节点的转发实现（/scan、MJPG、cmd_vel）
- YOLO 节点与 Nav2 语义代价层的对接实现

---

## 10. D1–D2 实操记录（可直接用于 README）

### 10.1 环境（2026-12-05 完成）

| 项 | 实际配置 |
|---|---|
| 宿主 | Windows 11 + WSL 2.5.6 / WSLg 1.0.66 |
| 发行版 | Ubuntu 22.04.5 LTS，rootfs 导入到 `D:\WSL\Ubuntu2204`（C 盘紧张） |
| 用户 | root（WSL 默认） |
| ROS2 | Humble，apt 走 USTC 镜像 |
| 仿真 | Gazebo 11.10.2 + TurtleBot3 burger |
| 开发板 | 尚未用到（D3 起） |

**安装要点（GitHub 被墙时的替代路径）**

1. WSL 发行版：不从 Microsoft Store 拉（`wsl --install` 会连 GitHub 失败），改为下载 USTC 镜像的 rootfs 再导入：
```bash
# PowerShell
curl.exe -L -o D:\WSL\ubuntu2204.tar.gz https://mirrors.ustc.edu.cn/ubuntu-cloud-images/wsl/jammy/current/ubuntu-jammy-wsl-amd64-ubuntu22.04lts.rootfs.tar.gz
wsl --import Ubuntu-22.04 D:\WSL\Ubuntu2204 D:\WSL\ubuntu2204.tar.gz --version 2
wsl -d Ubuntu-22.04
```
2. ROS2 apt 源（USTC）+ GPG key（raw.githubusercontent 被墙，用 keyserver）：
```bash
sudo apt install -y curl gnupg lsb-release
curl -sSL "https://keyserver.ubuntu.com/pks/lookup?op=get&search=0xC1CF6E31E6BADE8868B172B4F42ED6FBAB17C654" | sudo gpg --dearmor -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=amd64 signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] https://mirrors.ustc.edu.cn/ros2/ubuntu jammy main" | sudo tee /etc/apt/sources.list.d/ros2.list
sudo apt update && sudo apt install -y ros-humble-desktop ros-humble-gazebo-ros-pkgs ros-humble-turtlebot3 ros-humble-turtlebot3-gazebo ros-humble-turtlebot3-teleop ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox
```
3. `~/.bashrc` 追加：
```bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=burger
export GAZEBO_MODEL_PATH=/opt/ros/humble/share/turtlebot3_gazebo/models
```

### 10.2 仿真运行顺序（4 个 WSL 窗口）

```bash
# 窗口 1：Gazebo 世界 + 机器人
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py

# 窗口 2：键盘遥控（w/x 线速度 ±0.01，a/d 角速度 ±0.1，s 停）
ros2 run turtlebot3_teleop teleop_keyboard

# 窗口 3：slam_toolbox 在线建图
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=True

# 窗口 4：rviz2 可视化（Fixed Frame 设为 map，打开 Map / LaserScan / RobotModel / TF）
rviz2
```

**建图操作**：遥控车贴墙慢速走一圈（前进 0.10–0.15 m/s，转向 0.3–0.5 rad/s），rviz 中灰色变白/黑即覆盖到。

**保存地图**（建图节点保持运行）：
```bash
ros2 run nav2_map_server map_saver_cli -f ~/map
ls -l ~/map.pgm ~/map.yaml
```
预期：`Map saved successfully`，生成 `~/map.pgm` + `~/map.yaml`。

**加载地图 + Nav2 导航**（先 Ctrl+C 停掉建图窗口，避免 map→odom 冲突；Gazebo 保持运行）：
```bash
ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True map:=$HOME/map.yaml
```
rviz 中：
1. **2D Pose Estimate**：在车所在位置点一下、朝车头方向拖箭头，给 AMCL 初始位姿；
2. 等紫色粒子云收拢（`ros2 topic echo /amcl_pose --once` 看协方差 x/y < 0.25）；
3. **Nav2 Goal**：在白色自由区点击并拖出朝向。

成功标志：出现绿色全局路径；Navigation 2 面板 `Feedback: active`，`Distance remaining` 递减，`Recoveries: 0`；到点停车。

### 10.3 踩坑记录

| 现象 | 原因 | 解决 |
|---|---|---|
| `wsl --install -d Ubuntu-22.04` 连接重置 | 发行版清单在 GitHub，被墙 | 下载 USTC rootfs + `wsl --import` |
| ROS GPG key 下载 403/404 | raw.githubusercontent / TUNA / USTC 的 ros.key 均不可用 | 用 `keyserver.ubuntu.com` 导出 dearmor |
| Gazebo 首次启动 30s 后 `Service /spawn_entity unavailable` | 首次加载世界超时，spawn 抢先执行 | 等待；失败时手动 `ros2 run gazebo_ros spawn_entity.py -entity burger -file .../turtlebot3_burger/model.sdf -x -2.0 -y -0.5 -z 0.01` |
| `ros2 run turtlebot3_teleop turtlebot3_teleop_key` 报 No executable | Humble 中可执行文件名为 `teleop_keyboard` | `ros2 run turtlebot3_teleop teleop_keyboard` |
| 车低速撞柱后侧翻 | Burger 两轮+万向轮、重心高，大角速度+碰撞易翻 | 服务复位：`ros2 service call /set_entity_state gazebo_msgs/srv/SetEntityState "{state: {name: burger, pose: {position: {x: -2.0, y: -0.5, z: 0.05}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}, reference_frame: world}}"` |
| rviz Map 显示 GLSL link error（active samplers ... same texture image unit） | WSLg/Mesa 下 rviz 着色器兼容问题 | 用兼容 GL 配置启动 rviz（如 `MESA_GL_VERSION_OVERRIDE=3.3 rviz2`）；仍不行则用 `map_to_image.py` 转图像 + rqt_image_view 兜底 |
| rviz 右侧 Docking / Selector 面板红色报错 | tb3 的 rviz 配置引用了尚未加载的 nav2 面板插件 | 不影响导航，忽略 |
| AMCL 粒子云一直不收拢 | 初始位姿与真实位置偏差大 | 重设 2D Pose Estimate；或重启 Gazebo+Nav2 后在出生点（map 原点，红绿轴线交点）设初始位姿 |

### 10.4 D1–D2 对实车的意义与影响

**结论**：上层链路（定位 → 规划 → 控制）已在仿真验证，实车只替换**传感器来源**和**执行器驱动**两层。D3–D6 的任务就是把实车的四类接口对齐到仿真的契约，上层零改动。

**（1）实车必须对齐的接口契约**

| 接口 | 类型 | 仿真来源 | 实车来源 |
|---|---|---|---|
| `/cmd_vel` | geometry_msgs/Twist | 键盘遥控 / Nav2 | 串口桥节点 → ESP32（D3） |
| `/odom` + `odom→base_footprint` TF | nav_msgs/Odometry + TF | Gazebo diff drive 插件 | ESP32 AB 编码器计数换算（D3） |
| `/scan` | sensor_msgs/LaserScan | Gazebo ray sensor | 香橙派跑 LD06 驱动转发（D4） |
| `map→odom` TF | TF | slam_toolbox / AMCL | 同（节点仍在笔记本，D5） |

这四样的话题名、消息类型、TF 父子关系不变，slam_toolbox / AMCL / Nav2 / rviz 配置即可原样迁移；这也是 D3–D6 的验收口径。

**（2）可直接复用的资产**

- 启动顺序与 Nav2 参数文件（作为实车调参起点）
- 建图 → 存图 → 加载流程与 `map.pgm` / `map.yaml` 格式（仿真地图作废，流程复用）
- rviz 配置（后续叠加摄像头、YOLO 检测框显示）
- 排错方法：`ros2 topic hz/echo`、`tf2_echo`、rviz 里"激光是否贴墙"的判读习惯

**（3）sim-to-real 差距与对策**

| 仿真的理想情况 | 实车的真实情况 | 影响与对策 |
|---|---|---|
| 里程计几乎无误差 | 打滑、轮径误差，10 m 偏几十厘米 | 靠 AMCL 激光纠偏；D3 做轮径/轴距标定；D5 用建图闭环误差量化 |
| 雷达 360°、无噪声、无遮挡 | LD06 有测距噪声，车体/支架挡部分角度 | 雷达抬高、必要时过滤扇区；slam_toolbox 参数微调；墙线会变毛 |
| 通信零延迟、零丢包 | WiFi 50–150 ms 延迟，可能瞬断 | ESP32 500 ms 看门狗、`/scan` 超时保护、实车速度更保守 |
| 电机响应理想、地面理想 | TT 电机扭矩小、摩擦不均、电压随电量下降 | Nav2 `max_vel` / 加速度下调；现场试转弯半径与打滑 |
| 翻车只是动画 | 翻车会摔硬件 | 更低速度、雷达与电池扎带防振 |

**（4）对后续排期的具体影响**

- **D3**：验收 = 发 `/cmd_vel` 车按 v/ω 动、`/odom` 数值合理（前进 1 m 约 +1）、断网 0.5 s 内停车。
- **D4**：验收 = 桌面能收到实车 `/scan`（约 10 Hz）且 TF 链完整，视频不挤占控制链路。
- **D5**：实车重扫地图（仿真地图作废）；对比建图闭环误差，检验编码器标定质量。
- **D6**：Nav2 参数从仿真值起步，按实车噪声与速度重调；关注 `Recoveries` 次数与碰撞。
- **D7 起**：YOLO 只改输入源（仿真图像 → 摄像头 MJPG），检测/规则逻辑不变。

**（5）面试表述**：这是标准的 **sim-to-real 工作流**——先在仿真验证上层算法与数据链路，再替换底层驱动迁移到实车；可给出仿真与实车的建图误差、导航成功率对比作为量化证据。
