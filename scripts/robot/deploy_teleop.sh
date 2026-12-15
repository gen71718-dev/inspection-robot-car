#!/bin/bash
# 上传最新 teleop_key.py 到香橙派、清残留遥控、确保桥节点在跑（免手输密码，经 WSL 的 sshpass）
set -u
PI="${PI_HOST:-10.42.0.1}"
PASS="${PI_PASS:-orangepi}"
SRC="/mnt/d/项目/巡检避障机器车/scripts/ros2/teleop_key.py"
SSHOPT="-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o ConnectTimeout=6 -o LogLevel=ERROR"
DST="/home/orangepi/teleop_key.py"
LOG="/home/orangepi/robot_bridge.log"

if [ ! -f "$SRC" ]; then echo "[x] 找不到 $SRC"; exit 1; fi
if ! sshpass -p "$PASS" ssh $SSHOPT "orangepi@$PI" "true" >/dev/null 2>&1; then
  echo "[x] 连不上香橙派 $PI：请确认已连 RobotCar 热点、香橙派已开机"
  exit 1
fi

LOCAL_MD5=$(md5sum "$SRC" | awk '{print $1}')
REMOTE_MD5=$(sshpass -p "$PASS" ssh $SSHOPT "orangepi@$PI" "md5sum $DST 2>/dev/null" | awk '{print $1}')
if [ "$LOCAL_MD5" != "$REMOTE_MD5" ]; then
  if ! sshpass -p "$PASS" ssh $SSHOPT "orangepi@$PI" "cat > $DST.new" < "$SRC"; then
    echo "[x] 上传 teleop_key.py 失败"; exit 1
  fi
  CHK_MD5=$(sshpass -p "$PASS" ssh $SSHOPT "orangepi@$PI" "md5sum $DST.new 2>/dev/null" | awk '{print $1}')
  if [ "$LOCAL_MD5" != "$CHK_MD5" ]; then
    echo "[x] 上传后校验不一致 ($LOCAL_MD5 vs $CHK_MD5)"; exit 1
  fi
  sshpass -p "$PASS" ssh $SSHOPT "orangepi@$PI" "mv -f $DST.new $DST"
  echo "已上传新版 teleop_key.py (md5 $LOCAL_MD5)"
else
  echo "teleop_key.py 已是最新"
fi

# 清残留遥控（方括号避免 pkill -f 匹配到自身命令行）；桥不在才启动，避免打断正在跑的建图/导航
OUT=$(sshpass -p "$PASS" ssh $SSHOPT "orangepi@$PI" "pkill -f '[t]eleop_key.py'; sleep 1; if ! pgrep -f '[r]obot_bridge.py' >/dev/null; then nohup bash /home/orangepi/run_robot_bridge.sh >> $LOG 2>&1 & sleep 7; fi; pgrep -f '[r]obot_bridge.py' >/dev/null && echo BRIDGE_OK || echo BRIDGE_DOWN; tail -n 3 $LOG 2>/dev/null")
echo "$OUT"
if ! echo "$OUT" | grep -q "BRIDGE_OK"; then
  echo "[x] 桥节点没有在运行：等 5 秒再重开 teleop.bat，或重开 01/03"
  exit 1
fi
echo "$OUT" | grep -q "scan 0 帧/s" && echo "[!] 提示：桥日志 scan 0 帧/s = 雷达没数据（检查雷达是否转、线是否松）"

BRIDGE_SRC="/mnt/d/项目/巡检避障机器车/scripts/ros2/robot_bridge.py"
BRIDGE_LOCAL=$(md5sum "$BRIDGE_SRC" 2>/dev/null | awk '{print $1}')
BRIDGE_REMOTE=$(sshpass -p "$PASS" ssh $SSHOPT "orangepi@$PI" "md5sum /home/orangepi/robot_bridge.py 2>/dev/null" | awk '{print $1}')
if [ -n "$BRIDGE_LOCAL" ] && [ "$BRIDGE_LOCAL" != "$BRIDGE_REMOTE" ]; then
  echo "[!] 香橙派上的桥节点不是最新版：本次遥控先用旧桥；要更新请关掉导航窗口后重新双击 01 或 03（会自动上传新桥）"
fi
exit 0
