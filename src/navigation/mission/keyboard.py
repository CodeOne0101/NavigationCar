#!/usr/bin/env python3
"""桌面和支持按键事件的终端按住连续控制，普通终端使用点动。"""
import os
import re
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
SEND_PERIOD = 0.04
# Kitty 协议的 1、2、8 三个标志使普通字母也能报告按下、重复、松开。
KEY_QUERY = '\x1b[?u'
KEY_FLAGS = b'\x1b[?11u'
KEY_EVENT = re.compile(rb'\x1b\[(\d{1,7})(?:;(\d{1,3})(?::([123]))?)?u')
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


def terminal_events(keys, fd, data):
    print('终端连续控制。按住移动，松开或切换焦点停车。可同时按平移键和 J 或 K。')
    focused, space_down = True, False
    next_send = next_query = last_contact = monotonic()
    while rclpy.ok():
        now = monotonic()
        if now >= next_send:
            keys.poll()
            # Remote-SSH 断开后远端终端可能继续运行。仅在运动时探测客户端。
            moving = keys.move or keys.turn
            if moving and now - last_contact >= .25:
                keys.press('')
                keys.show('终端响应超时，已请求停车，请重新按键')
            else:
                if moving and now >= next_query:
                    print(KEY_QUERY, end='', flush=True)
                    next_query = now + .10
                keys.send()
            next_send = now + SEND_PERIOD
        # SSH 可能合并或拆分转义序列。未收全的部分留到下一次读取。
        packet = re.match(rb'\x1b\[[0-?]{0,24}[@-~]', data)
        if not packet:
            if data and not re.fullmatch(rb'\x1b(?:\[[0-?]{0,24})?', data):
                keys.press('')
                data = b''
            if not select.select([fd], [], [], max(0., next_send - monotonic()))[0]:
                continue
            chunk = os.read(fd, 256)
            if not chunk or b'\x03' in chunk:
                return
            data += chunk
            continue
        seq, data = packet.group(), data[packet.end():]
        if seq == KEY_FLAGS:
            last_contact = monotonic()
            continue
        if seq in (b'\x1b[O', b'\x1b[I'):
            focused = seq == b'\x1b[I'
            space_down = False
            keys.press('')
            continue
        event = KEY_EVENT.fullmatch(seq)
        if not event:
            keys.press('')
            continue
        code = int(event[1])
        mods = int(event[2] or 1) - 1
        kind = int(event[3] or 1)
        key = chr(code).lower() if code < 128 else ''
        if kind == 2 or not focused:
            continue
        if code == 27 or (mods & 4 and key == 'c'):
            return
        if key == ' ':
            space_down = kind == 1
            keys.press('')
        elif kind == 3:
            keys.release(key)
        elif not space_down and code not in (57441, 57447):  # 左右 Shift
            last_contact = monotonic()
            # 允许 Shift 和锁定键，其他组合键不作为运动指令。
            keys.press('' if mods & 0x3e else key, combine=True)


def request_events(fd):
    # 确认终端实际启用了事件上报，避免把只支持字符输入的终端当成连续控制。
    print('\x1b[>11u' + KEY_QUERY, end='', flush=True)
    deadline = monotonic() + .5
    data = b''
    while KEY_FLAGS not in data and len(data) < 256:
        if not select.select([fd], [], [], max(0., deadline - monotonic()))[0]:
            break
        chunk = os.read(fd, 256)
        if not chunk or b'\x03' in chunk:
            raise KeyboardInterrupt
        data += chunk
    return data


def terminal(keys):
    if not sys.stdin.isatty():
        sys.exit('键盘控制需要交互式终端')
    print(HELP)
    fd = sys.stdin.fileno()
    settings = termios.tcgetattr(fd)
    data = b''
    last_press = 0.
    try:
        tty.setcbreak(fd)
        if sys.stdout.isatty():
            try:
                data = request_events(fd)
                if KEY_FLAGS in data:
                    print('\x1b[?1004h', end='', flush=True)
                    return terminal_events(keys, fd, data.split(KEY_FLAGS, 1)[1])
            finally:
                if KEY_FLAGS in data:
                    print('\x1b[?1004l', end='', flush=True)
                print('\x1b[<u', end='', flush=True)
        print('终端点动模式。未检测到松键事件，连续输入依赖系统按键连发。')
        while rclpy.ok():
            keys.poll()
            if not data and not select.select([fd], [], [], SEND_PERIOD)[0]:
                # 普通终端没有松开事件，禁止用上次按键无限续发。
                if monotonic() - last_press >= .10:
                    keys.press('')
                continue
            data = data or os.read(fd, 256)
            if not data or data == b'\x1b' or b'\x03' in data:
                break
            # 方向键等转义序列可能以 A、C、D 结尾，不把它们当作运动键。
            keys.press('' if b'\x1b' in data or b' ' in data else chr(data[-1]))
            last_press = monotonic()
            data = b''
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
    timer.start(round(SEND_PERIOD * 1000))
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
                print('未安装 PyQt5，改用终端控制。')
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
