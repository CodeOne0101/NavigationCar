"""校验近场点云，仅对键盘指令检查沿途净空。"""
from math import atan2, cos, hypot, sin
import numpy as np
from rclpy.time import Time


class Proximity:
    def __init__(self, length, width, stop_margin, slow_margin):
        # 以贴身停车圈为车体包络，扣除已计入包络的余量，保留原正前方制动距离。
        padding = min(.05, stop_margin)
        self.radius = hypot(length, width) + padding
        self.stop = stop_margin - padding
        self.slow = slow_margin - padding
        self.travel = np.arange(.025, self.slow, .025)
        self.stamp = 0
        self.reason = ''

    def update(self, msg):
        # 仅接收 cloud_filter 在扫描末时刻发出的紧密排列 XYZ 数据。
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        fields = [(f.name, f.offset, f.datatype, f.count) for f in msg.fields]
        if (msg.header.frame_id != 'base_link' or msg.height != 1 or msg.is_bigendian or
                msg.point_step != 12 or msg.row_step != 12*msg.width or len(msg.data) != msg.row_step or
                fields != [('x', 0, 7, 1), ('y', 4, 7, 1), ('z', 8, 7, 1)]):
            self.stamp = 0
            return
        cloud = np.frombuffer(msg.data, dtype='<f4').reshape(-1, 3)
        if not np.isfinite(cloud).all():
            self.stamp = 0
            return
        self.stamp = stamp
        self.xy = cloud[:, :2]

    def speed_scale(self, cmd):
        vx, vy = cmd.linear.x, cmd.linear.y
        speed = hypot(vx, vy)
        # 原地自旋不扩大外接圆，圈内障碍由 Collision Monitor 统一截停。
        if not speed or not len(self.xy):
            return 1.
        x, y = self.xy.T
        heading = atan2(vy, vx)
        # 按当前指令沿直线或圆弧每 2.5 cm 检查一次。弦方向为起止航向的中线。
        for distance in self.travel:
            half_turn = .5 * cmd.angular.z * distance / speed
            chord = distance * sin(half_turn) / half_turn if half_turn else distance
            dx = chord * cos(heading + half_turn)
            dy = chord * sin(heading + half_turn)
            if np.any((x-dx)**2 + (y-dy)**2 <= self.radius**2):
                return max(0., (distance-self.stop)/(self.slow-self.stop))
        return 1.

    def limit(self, cmd):
        scale = self.speed_scale(cmd)
        self.reason = '近场停车' if not scale else '近场减速' if scale < 1. else ''
        cmd.linear.x *= scale
        cmd.linear.y *= scale
        cmd.angular.z *= scale
        return cmd
