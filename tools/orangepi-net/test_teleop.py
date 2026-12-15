#!/usr/bin/env python3
"""teleop_key.py 端到端冒烟：订阅 /odom，喂键盘流 w -> 1.2s -> x -> k"""

import math
import subprocess
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

rclpy.init()
node = Node('teleop_watch')
state = {'x': 0.0, 'y': 0.0, 'th': 0.0, 'n': 0, 'vmax': 0.0}


def cb(m):
    p = m.pose.pose.position
    q = m.pose.pose.orientation
    state['x'] = p.x
    state['y'] = p.y
    state['th'] = 2.0 * math.atan2(q.z, q.w)
    state['n'] += 1
    state['vmax'] = max(state['vmax'], m.twist.twist.linear.x)


node.create_subscription(Odometry, 'odom', cb, 10)

t0 = time.time()
while time.time() - t0 < 2.0:
    rclpy.spin_once(node, timeout_sec=0.05)
x0, y0, th0 = state['x'], state['y'], state['th']

proc = subprocess.Popen([sys.executable, '/home/orangepi/teleop_key.py'],
                        stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)


def feed(s):
    proc.stdin.write(s)
    proc.stdin.flush()


# 等子节点完成导入/DDS 初始化后再喂键，否则 w/x/k 会在启动后被一次性吞掉
t0 = time.time()
while time.time() - t0 < 20.0:
    line = proc.stdout.readline()
    if not line:
        raise SystemExit('teleop 子进程意外退出')
    print('[child] ' + line.rstrip())
    if line.strip() == 'READY':
        break
else:
    raise SystemExit('等 READY 超时')

# 让 DDS 完成 pub/sub 发现
t0 = time.time()
while time.time() - t0 < 1.5:
    rclpy.spin_once(node, timeout_sec=0.05)

feed('w')
t0 = time.time()
while time.time() - t0 < 1.2:
    rclpy.spin_once(node, timeout_sec=0.02)
feed('x')
t0 = time.time()
while time.time() - t0 < 0.8:
    rclpy.spin_once(node, timeout_sec=0.02)
feed('k')
proc.stdin.close()
proc.wait(timeout=5)

dx = state['x'] - x0
dy = state['y'] - y0
dth = state['th'] - th0
print('odom_msgs=%d vmax=%.3f travel=%.3f dth=%.3f' %
      (state['n'], state['vmax'], math.hypot(dx, dy), dth))
rclpy.shutdown()
