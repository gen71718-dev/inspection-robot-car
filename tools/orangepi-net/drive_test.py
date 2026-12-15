#!/usr/bin/env python3
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

cmd_v = float(sys.argv[1]) if len(sys.argv) > 1 else 0.08
cmd_w = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
dur = float(sys.argv[3]) if len(sys.argv) > 3 else 3.0

rclpy.init()
n = Node('drive_test')
pub = n.create_publisher(Twist, '/cmd_vel', 10)
state = {'x': 0.0, 'y': 0.0, 'th': 0.0, 'v': 0.0, 'w': 0.0, 'msg': 0}


def cb(m):
    q = m.pose.pose.orientation
    state['x'] = m.pose.pose.position.x
    state['y'] = m.pose.pose.position.y
    state['th'] = 2.0 * math.atan2(q.z, q.w)
    state['v'] = m.twist.twist.linear.x
    state['w'] = m.twist.twist.angular.z
    state['msg'] += 1


n.create_subscription(Odometry, '/odom', cb, 10)

t0 = time.time()
while time.time() - t0 < 2.0:
    rclpy.spin_once(n, timeout_sec=0.05)
print('subs=%d odom_msgs=%d' % (pub.get_subscription_count(), state['msg']), flush=True)

x0, y0, th0 = state['x'], state['y'], state['th']
vmax = wmax = 0.0
t0 = time.time()
while time.time() - t0 < dur:
    m = Twist()
    m.linear.x = cmd_v
    m.angular.z = cmd_w
    pub.publish(m)
    rclpy.spin_once(n, timeout_sec=0.02)
    vmax = max(vmax, abs(state['v']))
    wmax = max(wmax, abs(state['w']))
    time.sleep(0.02)
print('during: vmax=%.3f wmax=%.3f' % (vmax, wmax), flush=True)

t0 = time.time()
while time.time() - t0 < 1.5:
    rclpy.spin_once(n, timeout_sec=0.05)
print('after: v=%.3f w=%.3f' % (state['v'], state['w']))
print('delta: dx=%.3f dy=%.3f dth=%.3f rad travel=%.3f m' %
      (state['x'] - x0, state['y'] - y0, state['th'] - th0,
       math.hypot(state['x'] - x0, state['y'] - y0)))

n.destroy_node()
rclpy.shutdown()
