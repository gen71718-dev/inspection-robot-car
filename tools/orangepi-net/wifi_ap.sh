#!/bin/bash
# 香橙派离线热点（实车用，与仿真小车 scripts/00~07.bat 无关）
# 用法: wifi_ap.sh [up|down|status]   默认 up
# 注意: AP 开启时不要跑 iw scan，会让 unisoc 固件挂掉，只能重启恢复
set -u
CON=robot-ap
SSID=RobotCar
IP=10.42.0.1

status() {
  nmcli -t -f NAME,DEVICE,STATE con show --active | grep "^$CON:" || echo "AP 未激活"
  ip -4 -br addr show wlan0 2>/dev/null | grep -q "$IP" && echo "IP $IP OK" || echo "IP $IP 未配置"
}

up() {
  nmcli -t -f NAME con show | grep -qx "$CON" \
    || nmcli con add type wifi ifname wlan0 con-name "$CON" ssid "$SSID"
  nmcli con mod "$CON" \
    802-11-wireless.ssid "$SSID" \
    802-11-wireless.mode ap \
    802-11-wireless.band bg \
    802-11-wireless.channel 6 \
    ipv4.method shared \
    ipv4.addresses "$IP/24" \
    ipv6.method ignore \
    connection.autoconnect yes
  # 开放网络：必须整段删掉 security，否则残留 psk 会导致 "secrets are required"
  nmcli con mod "$CON" remove 802-11-wireless-security 2>/dev/null || true
  nmcli con up "$CON" >/dev/null
  sleep 1
  echo "== 热点已启动 ssid=$SSID ip=$IP（开放，无密码）=="
  status
}

down() {
  nmcli con down "$CON" >/dev/null 2>&1 && echo "AP 已关闭" || echo "AP 本来就是关闭的"
}

case "${1:-up}" in
  up) up ;;
  down) down ;;
  status) status ;;
  *) echo "用法: $0 [up|down|status]"; exit 2 ;;
esac
