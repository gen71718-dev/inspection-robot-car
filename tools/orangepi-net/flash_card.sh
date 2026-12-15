#!/bin/bash
set -x
IMG="/mnt/d/项目/巡检避障机器车/downloads/Orangepizero2_3.0.6_ubuntu_jammy_server_linux5.16.17.img"
DEV=/dev/sde

ls -l "$IMG"
grep sde /proc/mounts || true
umount ${DEV}1 2>/dev/null || true

sync
time dd if="$IMG" of=$DEV bs=4M conv=fsync status=none
RC=$?
sync
echo DD_RC=$RC

blockdev --rereadpt $DEV
sleep 2
lsblk -o NAME,SIZE,TYPE $DEV
echo ---- sfdisk ----
sfdisk -d $DEV 2>/dev/null | head -20
echo ---- sha256 head 100M ----
head -c 104857600 "$IMG" | sha256sum
head -c 104857600 $DEV | sha256sum
echo ---- sha256 1.5G-1.6G ----
dd if="$IMG" bs=1M skip=1500 count=100 status=none | sha256sum
dd if=$DEV bs=1M skip=1500 count=100 status=none | sha256sum
echo DONE_FLASH
