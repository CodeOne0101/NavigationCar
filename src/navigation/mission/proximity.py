"""在发出本次速度前检查近场。最内圈另由 Nav2 Collision Monitor 独立截停。"""
from math import hypot
import numpy as np
from rclpy.time import Time


class Proximity:
    def __init__(self, length, width, stop_margin, slow_margin):
        self.half = np.array([length, width])
        radius = hypot(length, width)
        self.inner = radius + min(.05, stop_margin)
        self.stop = radius + stop_margin
        self.slow = radius + slow_margin
        self.stamp = 0
        self.scale = 1.
        self.restricted = 0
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
        self.r = np.linalg.norm(self.xy, axis=1)
        # 从矩形车体最近点指向障碍。只在沿此法向明确远离且不自旋时允许退让。
        self.gap = np.sign(self.xy) * np.maximum(np.abs(self.xy) - self.half, 0.)

    def limit(self, cmd, measured):
        vx, vy = cmd.linear.x, cmd.linear.y
        speed = hypot(vx, vy)
        if not speed and not cmd.angular.z:
            return cmd
        retreat = np.zeros(len(self.r), dtype=bool)
        if speed and not cmd.angular.z and abs(measured.angular.z) < .06:
            retreat = ((self.gap @ [vx, vy] < -.01 * speed) &
                       (self.xy @ [vx, vy] < 0.) &
                       (self.gap @ [measured.linear.x, measured.linear.y] <= .002))
        close = self.r <= self.stop
        if np.any(self.r <= self.inner) or np.any(close & ~retreat):
            target, reason = 0., '近场停车'
        elif np.any(close):
            target, reason = min(1., .15/speed), '低速远离障碍'
        elif np.count_nonzero((self.r <= self.slow) & ~retreat) >= 2:
            target, reason = .35, '近场减速'
        else:
            target, reason = 1., ''

        # 进入危险区立即降速。退出后等 0.2 s 的新观测再逐步恢复，抑制边界抖动。
        if target <= self.scale:
            self.restricted = self.stamp
            self.scale = target
            self.reason = reason
        elif self.stamp - self.restricted >= 200_000_000:
            self.scale = min(target, self.scale + .1)
            self.reason = reason if self.scale >= target else '近场恢复中'
        cmd.linear.x *= self.scale
        cmd.linear.y *= self.scale
        cmd.angular.z *= self.scale
        return cmd
