#!/bin/bash
# 雷达链路自检：上传 lidar_check.py -> 停桥/停遥控 -> ESP32 串口自检 L 命令 -> 重启桥（免手输密码）
set -u
PI="${PI_HOST:-10.42.0.1}"
PASS="${PI_PASS:-orangepi}"
SRC="/mnt/d/项目/巡检避障机器车/scripts/robot/lidar_check.py"
SSHOPT="-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o ConnectTimeout=6 -o LogLevel=ERROR"
DST="/home/orangepi/lidar_check.py"
LOG="/home/orangepi/robot_bridge.log"

if [ ! -f "$SRC" ]; then echo "[x] 找不到 $SRC"; exit 1; fi
if ! sshpass -p "$PASS" ssh $SSHOPT "orangepi@$PI" "true" >/dev/null 2>&1; then
  echo "[x] 连不上香橙派 $PI：请确认已连 RobotCar 热点、香橙派已开机"
  exit 1
fi

if ! sshpass -p "$PASS" ssh $SSHOPT "orangepi@$PI" "cat > $DST.new" < "$SRC"; then
  echo "[x] 上传 lidar_check.py 失败"; exit 1
fi
sshpass -p "$PASS" ssh $SSHOPT "orangepi@$PI" "mv -f $DST.new $DST"

echo "== 停掉遥控和桥节点（清串口）=="
sshpass -p "$PASS" ssh $SSHOPT "orangepi@$PI" "pkill -f '[t]eleop_key.py'; sleep 1; pkill -f '[r]obot_bridge.py'; sleep 1; true"

echo "== ESP32 雷达自检（约 6 秒）=="
sshpass -p "$PASS" ssh $SSHOPT "orangepi@$PI" "timeout 15 python3 $DST" || true

echo "== 重新启动桥节点 =="
OUT=$(sshpass -p "$PASS" ssh $SSHOPT "orangepi@$PI" "nohup bash /home/orangepi/run_robot_bridge.sh >> $LOG 2>&1 & sleep 9; tail -n 3 $LOG 2>/dev/null")
echo "$OUT"
if echo "$OUT" | grep -q "robot_bridge v5"; then
  echo "== 桥节点 v5 已重启 =="
else
  echo "[!] 桥日志里没看到 robot_bridge v5，请把上面输出发我"
fi
exit 0
