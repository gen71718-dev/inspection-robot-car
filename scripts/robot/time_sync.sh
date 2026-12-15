#!/bin/bash
# 把香橙派时钟对准本机（WSL）：连续时间戳流经同一条 SSH 送过去，香橙派读完最后一条再设时（误差约 0.1s）
set -u
PI="${PI_HOST:-10.42.0.1}"
PASS="${PI_PASS:-orangepi}"
SSHOPT="-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o ConnectTimeout=6 -o LogLevel=ERROR"

if ! sshpass -p "$PASS" ssh $SSHOPT "orangepi@$PI" "true" >/dev/null 2>&1; then
  echo "[x] 连不上香橙派 $PI：请确认已连 RobotCar 热点、香橙派已开机"
  exit 1
fi

OUT=$( ( for _ in $(seq 1 110); do date -u '+%Y-%m-%d %H:%M:%S.%3N'; sleep 0.04; done ) | \
  sshpass -p "$PASS" ssh $SSHOPT "orangepi@$PI" \
  "LAST=''; while IFS= read -r TS; do LAST=\$TS; done; [ -n \"\$LAST\" ] && echo '$PASS' | sudo -S date -u -s \"\$LAST\" >/dev/null 2>&1 && date -u +'%Y-%m-%d %H:%M:%S'" )
if [ $? -ne 0 ] || [ -z "$OUT" ]; then
  echo "[x] 校时失败：确认已连 RobotCar 热点、香橙派已开机"
  exit 1
fi
echo "香橙派(UTC): $OUT   本机(UTC): $(date -u +'%Y-%m-%d %H:%M:%S')"
