#!/usr/bin/env python3
"""在香橙派上直接测 ESP32 的雷达自检计数（需先停掉桥节点，由 lidar_check.sh 负责停/重启）"""
import time

import serial

PORT = '/dev/ttyUSB0'
BAUD = 921600


def wait_token(ser, tok, timeout):
    t0 = time.time()
    acc = b''
    while time.time() - t0 < timeout:
        acc += ser.read(256)
        if tok in acc:
            return acc
    return acc


def main():
    ser = serial.Serial(PORT, BAUD, timeout=0.2)
    # 硬复位 ESP32 回到普通 USB 模式（和桥节点启动时一样）
    ser.setDTR(False)
    ser.setRTS(True)
    time.sleep(0.1)
    ser.setRTS(False)
    time.sleep(2.5)
    ser.reset_input_buffer()

    ser.write(b'P\n')
    out = wait_token(ser, b'PONG', 2)
    print('PING:', 'PONG' if b'PONG' in out else 'NO_PONG')

    ser.write(b'?\n')
    out = wait_token(ser, b'INFO,', 1.5)
    for line in out.splitlines():
        if line.startswith(b'INFO,'):
            print('FIRMWARE:', line.decode(errors='replace'))

    ser.reset_input_buffer()
    ser.write(b'L\n')
    t0 = time.time()
    acc = b''
    while time.time() - t0 < 3.0:
        acc += ser.read(256)
        if b'L,' in acc and b'\n' in acc:
            break
    res = [l.decode(errors='replace') for l in acc.splitlines() if l.startswith(b'L,')]
    if res:
        print('LIDAR_SELFTEST:', res[-1])
        try:
            parts = res[-1].split(',')
            total = int(parts[1])
            ok = int(parts[2])
        except Exception:
            total = ok = 0
        if total == 0:
            print('RESULT: 雷达没有字节进 ESP32（UART2 收不到）')
            print('  查：雷达是否在转 / 雷达供电与接地 / 雷达 TX 是否接到 GPIO16')
        elif ok < total * 0.5:
            print('RESULT: 雷达有字节但 CRC 大量失败（波特率/干扰/接线问题）')
        else:
            print('RESULT: 雷达数据正常进了 ESP32，问题在桥节点转发/读取，把本输出发我')
    else:
        print('RESULT: 没收到 L 自检返回（ESP32 串口或固件异常）')
    ser.close()


if __name__ == '__main__':
    main()
