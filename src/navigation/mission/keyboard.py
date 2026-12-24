#!/usr/bin/env python3
"""在独立终端读取全向按键。所有运动请求都由 mission 授权和限速。"""
import os
import select
import signal
import sys
import termios
import tty
from math import hypot
from time import monotonic

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import Trigger
from teleop_twist_keyboard import moveBindings


LINEAR_SPEED = 0.80
YAW_RATE = 1.50


def main():
    if not sys.stdin.isatty():
        sys.exit('请在交互式终端中运行键盘控制')
    # 在关闭 ROS 上下文前发出零速，并恢复终端输入模式。
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = rclpy.create_node('keyboard')
    pub = node.create_publisher(TwistStamped, '/teleop/velocity', 1)
    manual = node.create_client(Trigger, '/mission/manual')
    node.create_subscription(String, '/mission/status', lambda msg: print(msg.data), 1)
    print('回车申请键盘控制，导航中首次回车只取消导航。等待“键盘已就绪”后再操作。')
    print('i / , 前进后退   J / L 左右移   j / l 左右转   U O M > 斜移   u o m . 边走边转')
    print(f'键盘目标为 {LINEAR_SPEED:.2f} m/s、{YAW_RATE:.2f} rad/s，实际输出受限速和防撞约束。')
    print('大写键按住 Shift。按住上述字母或标点连续点动，空格停，q 或 Ctrl+C 退出。')

    def send(key=''):
        x, y, _, w = moveBindings.get(key, (0, 0, 0, 0))
        msg = TwistStamped()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = node.get_clock().now().to_msg()
        speed = LINEAR_SPEED / max(1., hypot(x, y))
        msg.twist.linear.x, msg.twist.linear.y = speed*x, speed*y
        msg.twist.angular.z = YAW_RATE*w
        pub.publish(msg)

    fd = sys.stdin.fileno()
    settings = termios.tcgetattr(fd)
    pending = None
    last_press = 0.
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.)
            if pending is not None and pending.done():
                if not pending.result().success:
                    print(pending.result().message)
                pending = None
            if not select.select([fd], [], [], 0.05)[0]:
                # 空闲时只发零速心跳，不给上次按键换时间戳续发。
                if monotonic()-last_press >= .10:
                    send()
                continue
            data = os.read(fd, 256)
            if not data or data[-1:] == b'q':
                break
            key = chr(data[-1])
            if key in ('\n', '\r') and pending is None:
                if manual.service_is_ready():
                    pending = manual.call_async(Trigger.Request())
                else:
                    print('尚未连接 /mission/manual，请先启动整车节点')
            send(key)
            last_press = monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            send()
        if os.isatty(fd):
            termios.tcsetattr(fd, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
