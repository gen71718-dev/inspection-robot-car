#!/usr/bin/env python3
"""键盘遥控 /cmd_vel（在 Pi 的 SSH 终端里跑）

按键（按一下切到一个固定指令，不是按住）：
  w 前进   s 后退   a 左转   d 右转
  q 左前   e 右前   x 或空格 停车
  1/2/3 速度档 0.08 / 0.15 / 0.25 m/s（默认 2）
  k 退出（退出前自动发 0）

指令 20 Hz 持续发布，按下按键的瞬间立即发一次；流程退出/断流 0.4 s 后桥节点会发 0，ESP32 再 500 ms 看门狗兜底。
"""

import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

PUB_HZ = 20.0
TURN_RAD_S = 0.6
SPEEDS = [0.08, 0.15, 0.25]
# 粘性指令的安全兜底：这么久没按键就自动停车（SSH 断线察觉不到时防车自己一直跑）
STICKY_TIMEOUT = 30.0

HELP = """\
键盘遥控（w/s/a/d，q/e 斜向，x 停车，1/2/3 速度档，k 退出）
"""


class TeleopKey(Node):
    def __init__(self):
        super().__init__('teleop_key')
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.speed_idx = 1
        self.v = 0.0
        self.w = 0.0
        self.last_pub = 0.0
        self.last_key = time.time()

    def status(self):
        print('v=%+.2f m/s  w=%+.2f rad/s  |  档位 %d (%.2f m/s)  [w/s/a/d q/e x 1/2/3 k]' %
              (self.v, self.w, self.speed_idx + 1, SPEEDS[self.speed_idx]), flush=True)

    def on_key(self, ch):
        spd = SPEEDS[self.speed_idx]
        if ch == 'w':
            self.v, self.w = spd, 0.0
        elif ch == 's':
            self.v, self.w = -spd, 0.0
        elif ch == 'a':
            self.v, self.w = 0.0, TURN_RAD_S
        elif ch == 'd':
            self.v, self.w = 0.0, -TURN_RAD_S
        elif ch == 'q':
            self.v, self.w = spd, TURN_RAD_S
        elif ch == 'e':
            self.v, self.w = spd, -TURN_RAD_S
        elif ch in ('x', ' '):
            self.v, self.w = 0.0, 0.0
        elif ch == '1':
            self.speed_idx = 0
        elif ch == '2':
            self.speed_idx = 1
        elif ch == '3':
            self.speed_idx = 2
        else:
            return
        self.last_key = time.time()
        self.status()
        self.publish_now()

    def publish_now(self):
        msg = Twist()
        msg.linear.x = self.v
        msg.angular.z = self.w
        self.pub.publish(msg)
        self.last_pub = time.time()

    def publish_due(self):
        now = time.time()
        if (self.v or self.w) and now - self.last_key > STICKY_TIMEOUT:
            self.v = self.w = 0.0
            self.last_key = now
            print('%.0f 秒无按键，自动停车' % STICKY_TIMEOUT, flush=True)
            self.publish_now()
            return
        if now - self.last_pub >= 1.0 / PUB_HZ:
            self.publish_now()


def main():
    rclpy.init()
    node = TeleopKey()
    is_tty = sys.stdin.isatty()
    fd = sys.stdin.fileno()
    old = None
    if is_tty:
        old = termios.tcgetattr(fd)
        tty.setcbreak(fd)
    print(HELP, end='')
    node.status()
    print('等待桥节点连接...', end='', flush=True)
    t0 = time.time()
    while rclpy.ok() and node.pub.get_subscription_count() == 0 and time.time() - t0 < 5.0:
        time.sleep(0.05)
    print('已连接' if node.pub.get_subscription_count() > 0 else '没发现桥节点（继续运行，可能没反应）')
    if not is_tty:
        print('READY', flush=True)
    try:
        node.publish_now()
        while rclpy.ok():
            # 节点只发不收，不需要 spin_once（它 0.05s 的超时会拖慢按键响应）
            if select.select([sys.stdin], [], [], 0.005)[0]:
                ch = sys.stdin.read(1)
                if ch == '' or ch in ('k', 'K', '\x03'):
                    break
                node.on_key(ch)
            node.publish_due()
    finally:
        if old is not None:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
        node.v = node.w = 0.0
        for _ in range(3):
            node.publish_now()
            time.sleep(0.02)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
