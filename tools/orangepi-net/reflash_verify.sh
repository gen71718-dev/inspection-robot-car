#!/bin/bash
IMG="/mnt/d/项目/巡检避障机器车/downloads/Orangepizero2_3.0.6_ubuntu_jammy_server_linux5.16.17.img"
echo "== dd image =="
dd if="$IMG" of=/dev/sde bs=4M conv=fsync status=none && echo DD_OK || echo DD_FAIL
sync
sleep 2
echo "== compare first 100MB =="
a=$(dd if="$IMG" bs=1M count=100 status=none | sha256sum | awk '{print $1}')
b=$(dd if=/dev/sde bs=1M count=100 status=none | sha256sum | awk '{print $1}')
echo "IMG=$a"; echo "SD =$b"
[ "$a" = "$b" ] && echo HEAD_MATCH || echo HEAD_DIFF
echo "== compare at 1.6GB tail of image =="
a=$(dd if="$IMG" bs=1M skip=1500 count=100 status=none | sha256sum | awk '{print $1}')
b=$(dd if=/dev/sde bs=1M skip=1500 count=100 status=none | sha256sum | awk '{print $1}')
[ "$a" = "$b" ] && echo TAIL_MATCH || echo TAIL_DIFF
echo "== fsck ro =="
e2fsck -fn /dev/sde1 2>&1 | tail -2
