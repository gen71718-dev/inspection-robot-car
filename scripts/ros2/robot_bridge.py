#!/usr/bin/env python3
"""统一底盘桥：/cmd_vel <-> 串口，雷达与里程计共用一路 921600 二进制流

ESP32 在 B,1 透传模式下把两路数据混在一起发出来：
  LD06 帧    54 2C + 45 字节，共 47；CRC8(poly 0x4D, MSB first) 覆盖 0..45
  里程计包   A5 5A 01 | x(i32) y(i32) th_mrad(i32) v_mm_s(i16) w_mrad_s(i16) | crc8(2..18)
            每 50 ms 一包，小端

下行：
  B,1  进透传（固件进入时会先停电机，所以顺序必须是 B,1 -> M,1）
  M,1  电机使能
  Z    里程计清零
  C,<v_mm_s>,<w_mrad_s>  20 Hz；0.4 s 没收到 /cmd_vel 就发 0,0
  ESP32 自身 500 ms 看门狗兜底

发布 /scan(10Hz)、/odom(20Hz) 与 TF odom->base_footprint
"""

import math
import struct
import time

import rclpy
import serial
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

PORT = '/dev/ttyUSB0'
BAUD = 921600
CMD_HZ = 20.0
CMD_TIMEOUT = 0.4
BINS = 720
RANGE_MIN = 0.02
RANGE_MAX = 12.0
MIN_CONF = 0
PUB_HZ = 10.0
FALLBACK_SPAN_DEG = 9.6
# 扫描戳比当前时钟回退 80 ms：确保 WSL 侧 TF 缓冲里已有对应时刻的 odom 变换
SCAN_STAMP_DELAY = 0.08
FRAME_ODOM = 'odom'
FRAME_BASE = 'base_footprint'
FRAME_LASER = 'laser'

CRC_TABLE = []
for _i in range(256):
    _c = _i
    for _ in range(8):
        _c = ((_c << 1) ^ 0x4D) & 0xFF if _c & 0x80 else (_c << 1) & 0xFF
    CRC_TABLE.append(_c)


def crc8(data):
    crc = 0
    for b in data:
        crc = CRC_TABLE[(crc ^ b) & 0xFF]
    return crc


class RobotBridge(Node):
    def __init__(self):
        super().__init__('robot_bridge')
        self.serial_group = MutuallyExclusiveCallbackGroup()
        self.cmd_group = MutuallyExclusiveCallbackGroup()
        self.scan_group = MutuallyExclusiveCallbackGroup()
        self.odom_group = MutuallyExclusiveCallbackGroup()

        # Nav2 / slam_toolbox / RViz 订阅 /scan /odom 全是 best effort；
        # 用 reliable 发布时网络一抖写队列会卡住发布线程，这里统一 best effort
        self.odom_pub = self.create_publisher(Odometry, 'odom', qos_profile_sensor_data)
        self.scan_pub = self.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10,
                                 callback_group=self.cmd_group)

        self.ser = serial.Serial(PORT, BAUD, timeout=0.05)
        self.ser.reset_input_buffer()
        self.hard_reset()

        if not self.enter_bridge():
            raise RuntimeError('ESP32 没有进入透传模式（B,1 无应答）')
        if not self.send_cmd_wait(b'M,1\n', b'OK,M,1', 5):
            raise RuntimeError('ESP32 没有使能电机（M,1 无应答）')
        self.ser.write(b'Z\n')
        if not self.wait_token(b'OK,Z', 1):
            self.get_logger().warn('Z 清零无应答（继续运行）')
        self.get_logger().info('ESP32 透传 + 使能 + 清零就绪')

        self.buf = bytearray()
        self.bins = [RANGE_MAX] * BINS
        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.last_cmd = 0.0
        self.cmd_rx = 0
        self.tx_count = 0

        self.frames = 0
        self.bad = 0
        self.pkts = 0
        self.last_stat = time.time()
        self.pending_odom = None

        self.create_timer(1.0 / 100.0, self.poll, callback_group=self.serial_group)
        self.create_timer(1.0 / 50.0, self.publish_odom, callback_group=self.odom_group)
        self.create_timer(1.0 / PUB_HZ, self.publish_scan, callback_group=self.scan_group)
        self.create_timer(1.0 / CMD_HZ, self.send_cmd, callback_group=self.cmd_group)
        self.get_logger().info('robot_bridge v5 已启动：%s @ %d（线程分离+best effort，雷达角度取负转CCW，scan戳-80ms）' % (PORT, BAUD))

    # ---------- 启动握手 ----------
    def wait_token(self, token, timeout):
        t0 = time.time()
        acc = b''
        while time.time() - t0 < timeout:
            acc += self.ser.read(256)
            if token in acc:
                return True
        return False

    def send_cmd_wait(self, cmd, token, tries, per=0.5):
        # 每轮重发命令；上一轮残留回答先清掉，避免把旧应答当本轮成功
        for _ in range(tries):
            self.ser.write(cmd)
            if self.wait_token(token, per):
                return True
            self.ser.reset_input_buffer()
        return False

    def hard_reset(self):
        # CP2102 自动复位电路：IO0 保持高（DTR 释放），EN 拉低再释放
        self.ser.setDTR(False)
        self.ser.setRTS(True)
        time.sleep(0.1)
        self.ser.setRTS(False)
        time.sleep(2.5)
        self.ser.reset_input_buffer()

    def enter_bridge(self):
        for attempt in range(3):
            if self.send_cmd_wait(b'B,1\n', b'OK,B,1', 4):
                return True
            self.get_logger().warn('B,1 第 %d 轮无应答，硬复位 ESP32 后重试' % (attempt + 1))
            self.hard_reset()
        return False

    # ---------- 下行 ----------
    def on_cmd(self, msg):
        self.cmd_v = msg.linear.x
        self.cmd_w = msg.angular.z
        self.last_cmd = time.time()
        self.cmd_rx += 1
        if self.cmd_rx == 1 or self.cmd_rx % 20 == 0:
            self.get_logger().info('cmd_vel #%d v=%.3f w=%.3f' %
                                   (self.cmd_rx, self.cmd_v, self.cmd_w))

    def send_cmd(self):
        if time.time() - self.last_cmd > CMD_TIMEOUT:
            v, w = 0.0, 0.0
        else:
            v, w = self.cmd_v, self.cmd_w
        self.ser.write(('C,%d,%d\n' % (round(v * 1000), round(w * 1000))).encode())
        self.tx_count += 1
        if (v or w) and self.tx_count % 20 == 0:
            self.get_logger().info('TX C,%d,%d' % (round(v * 1000), round(w * 1000)))

    # ---------- 上行解包 ----------
    def poll(self):
        n = self.ser.in_waiting
        if n:
            self.buf += self.ser.read(n)
        d = self.buf
        i = 0
        L = len(d)
        while i < L:
            if d[i] == 0x54 and i + 1 < L and d[i + 1] == 0x2C:
                if i + 47 > L:
                    break
                f = d[i:i + 47]
                if crc8(f[:46]) != f[46]:
                    self.bad += 1
                    i += 1
                    continue
                self.add_frame(f)
                i += 47
            elif d[i] == 0xA5 and i + 1 < L and d[i + 1] == 0x5A:
                if i + 20 > L:
                    break
                p = d[i:i + 20]
                if p[2] != 0x01 or crc8(p[2:19]) != p[19]:
                    i += 1
                    continue
                self.on_packet(p)
                i += 20
            else:
                i += 1
        del d[:i]

        now = time.time()
        if now - self.last_stat >= 5.0:
            dt = now - self.last_stat
            self.get_logger().info('scan %.0f 帧/s 坏帧 %d；odom %.0f 包/s' %
                                   (self.frames / dt, self.bad, self.pkts / dt))
            self.frames = 0
            self.bad = 0
            self.pkts = 0
            self.last_stat = now

    def add_frame(self, f):
        self.frames += 1
        start = (f[4] | f[5] << 8) / 100.0
        end = (f[42] | f[43] << 8) / 100.0
        if end < start:
            end += 360.0
        span = end - start
        if not 0.0 < span <= 30.0:
            span = FALLBACK_SPAN_DEG
        step = span / 11.0
        for k in range(12):
            dist = f[6 + 3 * k] | f[7 + 3 * k] << 8
            conf = f[8 + 3 * k]
            if dist <= 0 or dist > RANGE_MAX * 1000 or conf < MIN_CONF:
                continue
            # LD06 原始角度顺时针增大（左手系），取负转成 ROS 逆时针；安装朝向偏角由 laser_tf.txt YAW_DEG 修正
            ang = math.radians(-(start + step * k)) % (2.0 * math.pi)
            self.bins[int(ang / (2.0 * math.pi) * BINS) % BINS] = dist / 1000.0

    def on_packet(self, p):
        self.pkts += 1
        self.pending_odom = struct.unpack('<iiihh', p[3:19])

    def publish_odom(self):
        data = self.pending_odom
        if data is None:
            return
        self.pending_odom = None
        x_mm, y_mm, th_mrad, v_mm, w_mrad = data
        yaw = th_mrad / 1000.0
        qz = math.sin(yaw / 2.0)
        qw = math.cos(yaw / 2.0)
        stamp = self.get_clock().now().to_msg()

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = FRAME_ODOM
        odom.child_frame_id = FRAME_BASE
        odom.pose.pose.position.x = x_mm / 1000.0
        odom.pose.pose.position.y = y_mm / 1000.0
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = v_mm / 1000.0
        odom.twist.twist.angular.z = w_mrad / 1000.0
        self.odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = FRAME_ODOM
        tf.child_frame_id = FRAME_BASE
        tf.transform.translation.x = x_mm / 1000.0
        tf.transform.translation.y = y_mm / 1000.0
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf)

    def publish_scan(self):
        msg = LaserScan()
        msg.header.stamp = (self.get_clock().now() - Duration(seconds=SCAN_STAMP_DELAY)).to_msg()
        msg.header.frame_id = FRAME_LASER
        msg.angle_min = 0.0
        msg.angle_max = 2.0 * math.pi * (BINS - 1) / BINS
        msg.angle_increment = 2.0 * math.pi / BINS
        msg.time_increment = 0.0
        msg.scan_time = 1.0 / PUB_HZ
        msg.range_min = RANGE_MIN
        msg.range_max = RANGE_MAX
        msg.ranges = [float(r) for r in self.bins]
        self.scan_pub.publish(msg)


def main():
    rclpy.init()
    node = RobotBridge()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            executor.shutdown()
        except Exception:
            pass
        try:
            node.ser.write(b'C,0,0\n')
            node.ser.write(b'M,0\n')
            node.ser.write(b'B,0\n')
            node.ser.close()
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
