#!/usr/bin/env python3
"""桌面按住连续控制，无桌面时使用终端点动。两种输入共用控制权和速度保护。"""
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


LINEAR_SPEED = 0.80
YAW_RATE = 1.50
# 车体系 X 向前、Y 向左。按键位置与平移方向一致。
MOVE = {
    'q': (1, 1),  'w': (1, 0),  'e': (1, -1),
    'a': (0, 1),  's': (-1, 0), 'd': (0, -1),
    'z': (-1, 1),               'c': (-1, -1),
}
TURN = {'j': 1, 'k': -1}
HELP = ('回车申请控制，等“键盘已就绪”后再操作。导航中首次回车只取消导航。\n'
        'W 前进    A 左移    S 后退    D 右移\n'
        'Q 左前    E 右前    Z 左后    C 右后\n'
        'J 逆时针    K 顺时针    空格停车    Esc 或 Ctrl+C 退出\n'
        f'目标 {LINEAR_SPEED:.2f} m/s、{YAW_RATE:.2f} rad/s    不区分大小写')


class Keyboard:
    def __init__(self, node):
        self.node = node
        self.pub = node.create_publisher(TwistStamped, '/teleop/velocity', 1)
        self.manual = node.create_client(Trigger, '/mission/manual')
        node.create_subscription(String, '/mission/status', lambda msg: self.status(msg.data), 10)
        self.pending = None
        self.move = self.turn = ''
        self.show = print

    def status(self, text):
        if text.startswith(('键盘已就绪', '键盘控制结束', '感知暂停', '感知恢复', '已申请键盘')):
            self.press('')
        self.show(text)

    def poll(self):
        rclpy.spin_once(self.node, timeout_sec=0.)
        if self.pending is not None and self.pending.done():
            response = self.pending.result()
            if not response.success:
                self.show(response.message)
            self.pending = None

    def press(self, key, combine=False):
        key = key.lower()
        if key in ('\n', '\r') and self.pending is None:
            if self.manual.service_is_ready():
                self.pending = self.manual.call_async(Trigger.Request())
            else:
                self.show('尚未连接 /mission/manual，请先启动整车节点')
        if key in MOVE:
            self.move = key
            if not combine:
                self.turn = ''
        elif key in TURN:
            self.turn = key
            if not combine:
                self.move = ''
        else:
            self.move = self.turn = ''
        self.send()

    def release(self, key):
        if key == self.move:
            self.move = ''
        if key == self.turn:
            self.turn = ''
        self.send()

    def send(self):
        x, y = MOVE.get(self.move, (0, 0))
        msg = TwistStamped()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = self.node.get_clock().now().to_msg()
        speed = LINEAR_SPEED / max(1., hypot(x, y))
        msg.twist.linear.x, msg.twist.linear.y = speed*x, speed*y
        msg.twist.angular.z = YAW_RATE * TURN.get(self.turn, 0)
        self.pub.publish(msg)


def terminal(keys):
    if not sys.stdin.isatty():
        sys.exit('终端点动需要交互式终端')
    print(HELP, '\n终端点动模式。连续输入依赖系统按键连发。')
    fd = sys.stdin.fileno()
    settings = termios.tcgetattr(fd)
    last_press = 0.
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            keys.poll()
            if not select.select([fd], [], [], 0.04)[0]:
                # 普通终端没有松开事件，禁止用上次按键无限续发。
                if monotonic() - last_press >= .10:
                    keys.press('')
                continue
            data = os.read(fd, 256)
            if not data or data == b'\x1b' or b'\x03' in data:
                break
            # 方向键等转义序列可能以 A、C、D 结尾，不把它们当作运动键。
            keys.press('' if b'\x1b' in data or b' ' in data else chr(data[-1]))
            last_press = monotonic()
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, settings)


def desktop(keys):
    from PyQt5.QtCore import Qt, QTimer, QEvent
    from PyQt5.QtWidgets import QApplication, QLabel, QVBoxLayout, QWidget

    class Panel(QWidget):
        space_down = False

        def keyPressEvent(self, event):
            if event.isAutoRepeat():
                return
            code = event.key()
            if code == Qt.Key_Escape or (code == Qt.Key_C and event.modifiers() & Qt.ControlModifier):
                self.close()
                return
            if code == Qt.Key_Space:
                self.space_down = True
                keys.press('')
                return
            if self.space_down or code == Qt.Key_Shift:
                return
            if code in (Qt.Key_Enter, Qt.Key_Return):
                key = '\r'
            elif event.modifiers() & (Qt.ControlModifier | Qt.AltModifier | Qt.MetaModifier):
                key = ''
            elif Qt.Key_A <= code <= Qt.Key_Z:
                key = chr(code)
            else:
                key = ''
            keys.press(key, combine=True)

        def keyReleaseEvent(self, event):
            if event.isAutoRepeat():
                return
            if event.key() == Qt.Key_Space:
                self.space_down = False
            elif Qt.Key_A <= event.key() <= Qt.Key_Z:
                keys.release(chr(event.key()).lower())

        def event(self, event):
            if event.type() in (QEvent.WindowDeactivate, QEvent.FocusOut, QEvent.Hide, QEvent.Close):
                self.space_down = False
                keys.press('')
            return super().event(event)

    app = QApplication([sys.argv[0]])
    panel = Panel()
    panel.setWindowTitle('全向小车 · 按住移动，松开或切换窗口停车')
    layout = QVBoxLayout(panel)
    layout.addWidget(QLabel(HELP + '\n按住平移键可同时按 J 或 K，松开对应按键停止该动作。'))
    state = QLabel('等待回车申请控制')
    layout.addWidget(state)

    def display(text):
        state.setText(text)
        print(text, flush=True)

    def tick():
        if not rclpy.ok():
            app.quit()
            return
        keys.poll()
        if panel.isActiveWindow():
            keys.send()
        else:
            keys.press('')

    keys.show = display
    timer = QTimer(panel)
    timer.timeout.connect(tick)
    timer.start(40)
    panel.show()
    # 在主循环中退出，避免在 Qt 回调中抛出 KeyboardInterrupt。
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    signal.signal(signal.SIGTERM, lambda *_: app.quit())
    app.exec_()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = rclpy.create_node('keyboard')
    keys = Keyboard(node)
    try:
        if '--terminal' not in sys.argv and (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
            try:
                desktop(keys)
                return
            except ImportError:
                print('未安装 PyQt5，改用终端点动。')
        terminal(keys)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            keys.press('')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
