#!/bin/sh
# 开机最早阶段：把网卡实况写盘并强配静态 IP
PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
LOG=/root/net-debug.log
{
  echo "=== EARLY $(date -Is 2>/dev/null || cat /proc/uptime) ==="
  echo "--- cmdline ---"; cat /proc/cmdline
  echo "--- /sys/class/net ---"; ls /sys/class/net
  echo "--- ip link ---"; ip -br link 2>&1
  echo "--- ip addr ---"; ip -br addr 2>&1
  echo "--- dmesg net ---"; dmesg 2>/dev/null | grep -iE 'stmmac|dwmac|eth[0-9]|phy|net:' | tail -40
  echo "--- dt ethernet ---"; for f in /proc/device-tree/ethernet*/status /proc/device-tree/soc/ethernet*/status; do [ -f "$f" ] && echo "$f: $(tr -d '\0' < "$f")"; done
  for d in /sys/class/net/*; do
    n=${d##*/}
    case "$n" in lo) continue ;; esac
    [ -e "$d/wireless" ] && continue
    ip link set dev "$n" up 2>&1
    ip addr replace 192.168.137.50/24 dev "$n" 2>&1
    ip route replace default via 192.168.137.1 dev "$n" 2>&1
    echo "early-config $n done"
  done
  echo "--- after ---"; ip -br addr 2>&1
} >> "$LOG" 2>&1
sync
