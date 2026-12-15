#!/bin/sh
# 开机后期（NetworkManager 之后）：记录状态，保底配 IP
PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
LOG=/root/net-debug.log
{
  echo "=== LATE $(date -Is 2>/dev/null || cat /proc/uptime) ==="
  echo "--- ip addr ---"; ip -br addr 2>&1
  echo "--- nmcli ---"; nmcli device status 2>&1; nmcli connection show 2>&1
  echo "--- nm keyfiles ---"; ls -la /run/NetworkManager/system-connections/ 2>&1
  echo "--- resolved ---"; resolvectl status 2>&1 | head -20
  for d in /sys/class/net/*; do
    n=${d##*/}
    case "$n" in lo) continue ;; esac
    [ -e "$d/wireless" ] && continue
    ip -4 addr show dev "$n" 2>/dev/null | grep -q '192.168.137.50' && continue
    ip link set dev "$n" up 2>&1
    ip addr replace 192.168.137.50/24 dev "$n" 2>&1
    ip route replace default via 192.168.137.1 dev "$n" 2>&1
    echo "late-config $n done"
  done
  echo "--- final ---"; ip -br addr 2>&1
} >> "$LOG" 2>&1
sync
