#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
jetauto_lidar_bridge —— 用我们验证过的裸串口实现，替代厂商的 rplidarNode
======================================================================

背景：厂商的 `rplidar_ros/rplidarNode` 跟这颗雷达（A1 固件 1.29 的克隆板）
对不上，`startScan` 稳定失败：

    原配置 scan_mode="Boost"  → scan mode 'Boost' is not supported
    改 Standard / 删掉该参数  → Can not start scan: 80008002 / 80008000

同一颗雷达、同一个 /dev/lidar，本文件这套裸协议实现可以正常出点。
所以本节点直接说 RPLIDAR 原生协议，绕开厂商 SDK，把结果发布成标准
`sensor_msgs/LaserScan`，下游（laser_filter / gmapping / rtabmap / rviz）完全不用改。

发布：
    话题  scan（相对名，由 launch 里的 remap 决定，通常是 /jetauto_1/scan_raw）
    类型  sensor_msgs/LaserScan

参数（全部私有 ~）：
    serial_port   /dev/lidar
    baud          115200
    frame_id      lidar_frame      ← 由 rplidar.launch 传 $(arg laser_frame)
    bins          360              一圈分多少格
    range_min     0.15
    range_max     12.0
    no_return     inf              inf=没打到东西用 inf（ROS 惯例）；max=用 range_max
    min_quality   1                回波质量门槛，低于它的点丢弃

作者备注：本文件与 /home/jetauto/lidar_view/lidar_view.py 使用同一套协议解析，
区别是这里用 rospy 发布，且只依赖标准库 + rospy（Python 2.7 / 3 都能跑）。
"""

from __future__ import print_function, division

import math
import os
import select
import sys
import termios
import time

import rospy
from sensor_msgs.msg import LaserScan

CMD_STOP = 0x25
CMD_SCAN = 0x20
CMD_GET_INFO = 0x50
CMD_GET_HEALTH = 0x52

MODELS = {0x18: "RPLIDAR A1", 0x41: "RPLIDAR A2", 0x42: "RPLIDAR A3",
          0x5F: "RPLIDAR S1", 0x62: "RPLIDAR S2", 0x63: "RPLIDAR S2E"}


# ----------------------------------------------------------------------
# 串口（POSIX / termios，机器人上只需要这一套）
# ----------------------------------------------------------------------
class SerialPort(object):
    def __init__(self, port, baud=115200):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = 0                       # iflag
        attrs[1] = 0                       # oflag
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0                       # lflag
        speed = getattr(termios, "B%d" % baud)
        attrs[4] = speed
        attrs[5] = speed
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def write(self, data):
        os.write(self.fd, bytes(bytearray(data)))

    def read(self):
        try:
            ready, _, _ = select.select([self.fd], [], [], 0.02)
            if not ready:
                return b""
            return os.read(self.fd, 8192)
        except OSError:
            return b""

    def close(self):
        try:
            os.close(self.fd)
        except OSError:
            pass


# ----------------------------------------------------------------------
# 原生协议
# ----------------------------------------------------------------------
class RPLidar(object):
    def __init__(self, port, baud=115200):
        self.ser = SerialPort(port, baud)
        self.buf = bytearray()

    # --- 底层 ---
    def send(self, cmd):
        self.ser.write((0xA5, cmd))

    def _fill(self, timeout=0.05):
        deadline = time.time() + timeout
        while time.time() < deadline:
            chunk = self.ser.read()
            if chunk:
                self.buf.extend(bytearray(chunk))
                return len(chunk)
            time.sleep(0.002)
        return 0

    def _take_header(self, timeout=2.0):
        deadline = time.time() + timeout
        while time.time() < deadline:
            self._fill(0.05)
            idx = self.buf.find(b"\xa5\x5a")
            if idx < 0:
                if len(self.buf) > 8:
                    del self.buf[:-1]
                continue
            if idx:
                del self.buf[:idx]
            if len(self.buf) < 7:
                continue
            word = (self.buf[2] | (self.buf[3] << 8) |
                    (self.buf[4] << 16) | (self.buf[5] << 24))
            size = word & 0x3FFFFFFF          # 高 2 位是 subtype，必须掩掉
            mode = self.buf[6]
            del self.buf[:7]
            return size, mode
        return None

    def _take_payload(self, size, timeout=2.0):
        deadline = time.time() + timeout
        while time.time() < deadline and len(self.buf) < size:
            self._fill(0.05)
        if len(self.buf) < size:
            return None
        # 用 bytearray：Python 2 里 bytes 就是 str，下标会取到字符而不是整数
        data = bytearray(self.buf[:size])
        del self.buf[:size]
        return data

    # --- 命令 ---
    def stop(self):
        self.send(CMD_STOP)
        time.sleep(0.2)
        self.buf = bytearray()

    def get_info(self):
        self.send(CMD_GET_INFO)
        hdr = self._take_header(1.5)
        if not hdr:
            return None
        data = self._take_payload(hdr[0], 1.5)
        if not data or len(data) < 7:
            return None
        return {"model_id": data[0],
                "model": MODELS.get(data[0], "未知(0x%02X)" % data[0]),
                "firmware": "%d.%d" % (data[2], data[1]),
                "hardware": data[3],
                "serial": "".join("%02X" % b for b in bytearray(data[4:20]))}

    def get_health(self):
        self.send(CMD_GET_HEALTH)
        hdr = self._take_header(1.5)
        if not hdr:
            return None
        data = self._take_payload(hdr[0], 1.5)
        if not data or len(data) < 3:
            return None
        return {"status": data[0], "error": (data[2] << 8) | data[1]}

    def start_scan(self, tries=3):
        for _ in range(tries):
            self.buf = bytearray()
            self.send(CMD_SCAN)
            if self._take_header(1.5):
                return True
            time.sleep(0.2)
            self.send(CMD_STOP)
            time.sleep(0.25)
        return False

    def points(self):
        """无限产出 (angle_deg, dist_mm, quality, new_rev)。"""
        idle = 0
        while True:
            while len(self.buf) < 5:
                if not self._fill(0.2):
                    idle += 1
                    if idle > 50:
                        raise IOError("扫描数据流中断")
            idle = 0
            n0, n1, n2, n3, n4 = (self.buf[0], self.buf[1], self.buf[2],
                                  self.buf[3], self.buf[4])
            del self.buf[:5]
            if (n0 & 0x01) == 0 and (n1 & 0x01) == 0:
                continue
            start = bool(n0 & 0x01)
            quality = n0 >> 2
            angle = ((n1 >> 1) | (n2 << 7)) / 64.0
            dist = (n3 | (n4 << 8)) / 4.0
            yield angle, dist, quality, start

    def close(self):
        try:
            self.stop()
        except Exception:                  # noqa: BLE001
            pass
        self.ser.close()


# ----------------------------------------------------------------------
# ROS 节点
# ----------------------------------------------------------------------
class Bridge(object):
    def __init__(self):
        self.port = rospy.get_param("~serial_port", "/dev/lidar")
        self.baud = int(rospy.get_param("~baud", 115200))
        self.frame = rospy.get_param("~frame_id", "lidar_frame")
        self.bins = int(rospy.get_param("~bins", 360))
        self.rmin = float(rospy.get_param("~range_min", 0.15))
        self.rmax = float(rospy.get_param("~range_max", 12.0))
        self.no_return = str(rospy.get_param("~no_return", "inf"))
        self.min_q = int(rospy.get_param("~min_quality", 1))
        # RPLIDAR 的角度是顺时针递增，ROS LaserScan 是逆时针 ⇒ 必须镜像。
        # 厂商驱动等价于 φ = π − θ 并把 ranges 逆序，这里用下标映射实现同样的效果。
        self.mirror = bool(rospy.get_param("~mirror", True))
        # 如果装好之后发现整体还差一个角度（比如差 180°），调这个就行（单位：度）
        self.angle_offset = float(rospy.get_param("~angle_offset", 0.0))

        self.pub = rospy.Publisher("scan", LaserScan, queue_size=2)
        self.lidar = None
        self.ranges = [0.0] * self.bins
        self.intens = [0.0] * self.bins
        self.have = False
        self.rev_time = time.time()
        self.pub_count = 0
        self.t_stat = time.time()

    # ---- 连接 ----
    def connect(self):
        self.lidar = RPLidar(self.port, self.baud)
        info = self.lidar.get_info() or {}
        health = self.lidar.get_health() or {}
        rospy.loginfo("雷达桥接：%s | %s 固件 %s 硬件 %s | 健康 status=%s error=%s",
                      self.port, info.get("model", "?"), info.get("firmware", "?"),
                      info.get("hardware", "?"), health.get("status"),
                      health.get("error"))
        self.lidar.stop()
        if not self.lidar.start_scan():
            raise IOError("雷达没有响应扫描命令")
        rospy.loginfo("扫描已启动，分辨率 %d 格/圈", self.bins)

    # ---- 设备角度 → LaserScan 下标 ----
    def ros_index(self, angle_deg):
        a = (angle_deg + self.angle_offset) % 360.0
        i = int(a / 360.0 * self.bins) % self.bins
        # 顺时针 → 逆时针 的镜像（等价于厂商驱动的 φ = π − θ + ranges 逆序）
        return (self.bins - i) % self.bins if self.mirror else i

    # ---- 发布一圈 ----
    def publish(self):
        now = rospy.Time.now()
        scan = LaserScan()
        scan.header.stamp = now
        scan.header.frame_id = self.frame
        scan.angle_min = -math.pi
        scan.angle_increment = 2.0 * math.pi / self.bins
        scan.angle_max = -math.pi + (self.bins - 1) * scan.angle_increment
        dt = max(1e-3, time.time() - self.rev_time)
        scan.scan_time = dt
        scan.time_increment = dt / self.bins
        scan.range_min = self.rmin
        scan.range_max = self.rmax
        empty = float("inf") if self.no_return == "inf" else self.rmax
        out = []
        for i in range(self.bins):
            r = self.ranges[i]
            if r > 0.0:
                out.append(min(max(r, self.rmin), self.rmax))
            else:
                out.append(empty)
        scan.ranges = out
        scan.intensities = list(self.intens)
        self.pub.publish(scan)
        self.pub_count += 1
        self.rev_time = time.time()

        if time.time() - self.t_stat > 10.0:
            valid = sum(1 for r in out if r != empty)
            rospy.loginfo("已发布 %d 圈，本圈有效点 %d/%d（%.0f%%）",
                          self.pub_count, valid, self.bins,
                          100.0 * valid / self.bins)
            self.t_stat = time.time()

    # ---- 主循环 ----
    def run(self):
        backoff = 1.0
        while not rospy.is_shutdown():
            try:
                self.connect()
                break
            except Exception as exc:       # noqa: BLE001
                rospy.logwarn("雷达连接失败：%s，%.0f 秒后重试", exc, backoff)
                try:
                    if self.lidar:
                        self.lidar.close()
                except Exception:          # noqa: BLE001
                    pass
                rospy.sleep(backoff)
                backoff = min(backoff * 2, 10.0)
        if rospy.is_shutdown():
            return

        while not rospy.is_shutdown():
            try:
                for angle, dist, quality, start in self.lidar.points():
                    if start:
                        if self.have:
                            self.publish()
                        self.ranges = [0.0] * self.bins
                        self.intens = [0.0] * self.bins
                        self.have = False
                    if quality < self.min_q or dist <= 0.0:
                        continue
                    i = self.ros_index(angle)
                    r = dist / 1000.0
                    if r > self.ranges[i]:
                        self.ranges[i] = r
                        self.intens[i] = float(quality)
                    self.have = True
            except Exception as exc:       # noqa: BLE001
                rospy.logerr("扫描中断：%s，重连", exc)
                try:
                    self.lidar.close()
                except Exception:          # noqa: BLE001
                    pass
                rospy.sleep(1.0)
                try:
                    self.connect()
                except Exception as exc2:  # noqa: BLE001
                    rospy.logerr("重连失败：%s", exc2)
                    rospy.sleep(2.0)

    def close(self):
        try:
            if self.lidar:
                self.lidar.close()
        except Exception:                  # noqa: BLE001
            pass


def main():
    rospy.init_node("jetauto_lidar_bridge")
    bridge = Bridge()
    rospy.on_shutdown(bridge.close)
    try:
        bridge.run()
    except rospy.ROSInterruptException:
        pass


if __name__ == "__main__":
    main()
