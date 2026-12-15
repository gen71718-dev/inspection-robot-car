#!/bin/bash
# 把项目里的 robot_bridge.py 上传到香橙派并重启桥节点（默认密码，免手输；Pi 无 sftp 用 cat 管道）
set -u
PI="${PI_HOST:-10.42.0.1}"
PASS="${PI_PASS:-orangepi}"
SRC="/mnt/d/项目/巡检避障机器车/scripts/ros2/robot_bridge.py"
SSHOPT="-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o ConnectTimeout=6 -o LogLevel=ERROR"
DST="/home/orangepi/robot_bridge.py"
LOG="/home/orangepi/robot_bridge.log"

if [ ! -f "$SRC" ]; then echo "[x] 找不到 $SRC"; exit 1; fi

if ! sshpass -p "$PASS" ssh $SSHOPT "orangepi@$PI" "cat > $DST.new" < "$SRC"; then
  echo "[x] 上传 robot_bridge.py 失败：确认已连 RobotCar 热点、香橙派已开机"
  exit 1
fi
LOCAL_MD5=$(md5sum "$SRC" | awk '{print $1}')
REMOTE_MD5=$(sshpass -p "$PASS" ssh $SSHOPT "orangepi@$PI" "md5sum $DST.new 2>/dev/null" | awk '{print $1}')
if [ -z "$REMOTE_MD5" ] || [ "$LOCAL_MD5" != "$REMOTE_MD5" ]; then
  echo "[x] 上传后校验不一致 ($LOCAL_MD5 vs $REMOTE_MD5)"
  exit 1
fi
sshpass -p "$PASS" ssh $SSHOPT "orangepi@$PI" "mv -f $DST.new $DST"
echo "已上传 robot_bridge.py (md5 $LOCAL_MD5)"

# 停旧桥 + 残留遥控（方括号避免 pkill -f 匹配到自身命令行）；旧日志挪走，后面只看本次启动输出
sshpass -p "$PASS" ssh $SSHOPT "orangepi@$PI" "pkill -f '[t]eleop_key.py'; sleep 1; pkill -f '[r]obot_bridge.py'; sleep 1; mv -f $LOG ${LOG}.prev 2>/dev/null; true"
sleep 1
OUT=$(sshpass -p "$PASS" ssh $SSHOPT "orangepi@$PI" "nohup bash /home/orangepi/run_robot_bridge.sh >> $LOG 2>&1 & sleep 9; cat $LOG 2>/dev/null")
echo "$OUT" | tail -n 12
if ! echo "$OUT" | grep -q "robot_bridge v5"; then
  echo "[x] 桥节点启动日志里没有 robot_bridge v5：新版可能没跑起来"
  exit 1
fi
