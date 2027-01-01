#!/usr/bin/env python3
"""Focused keyboard teleoperation for the simulated excavator only."""
from math import atan2, degrees
import signal
import time

from PyQt5.QtCore import Qt, QEvent, QTimer
from PyQt5.QtWidgets import QApplication, QGridLayout, QLabel, QWidget
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Joy, JointState
from std_msgs.msg import Bool, Int32MultiArray

GEARS = {1: .22, 2: .55, 3: 1.}
ROWS = [
    ('行走', '↑', '前进', '↓', '后退'),
    ('转向', '←', '向左', '→', '向右'),
    ('左履带', 'Q', '前进', 'Z', '后退'),
    ('右履带', 'E', '前进', 'C', '后退'),
    ('回转', 'A', '向左', 'D', '向右'),
    ('小臂', 'W', '伸出', 'S', '收回'),
    ('大臂', 'I', '下降', 'K', '提升'),
    ('铲斗', 'J', '收斗', 'L', '卸料'),
]
KEYS = {ord(c): c for c in 'QZECADWSIKJL'}
KEYS.update({Qt.Key_Up: '↑', Qt.Key_Down: '↓', Qt.Key_Left: '←', Qt.Key_Right: '→'})


def levers(held, gear):
    def axis(positive, negative):
        return (positive in held) - (negative in held)

    if held.intersection('QZEC'):
        left, right = axis('Q', 'Z'), axis('E', 'C')
    else:
        forward, turn = axis('↑', '↓'), axis('←', '→')
        left, right = forward-turn, forward+turn
        scale = max(1, abs(left), abs(right))
        left, right = left/scale, right/scale
    return [GEARS[gear]*v for v in (left, right, axis('A', 'D'), axis('I', 'K'),
                                     axis('S', 'W'), axis('J', 'L'))]


class Keyboard(Node):
    def __init__(self):
        super().__init__('excavator_keyboard')
        self.pub = self.create_publisher(Joy, '/grain/levers', 1)
        self.feedback = 0.
        self.was_locked = False
        self.estop = False
        self.create_subscription(Bool, '/grain/estop', self.halt, 1)
        self.heading = self.swing = 0.
        self.counts = '等待料区数据'
        self.create_subscription(PoseStamped, '/grain/base_pose', self.pose, 1)
        self.create_subscription(JointState, '/joint_states', self.joints, 1)
        self.create_subscription(Int32MultiArray, '/grain/counts', self.grains, 1)

    def halt(self, msg):
        self.estop |= msg.data

    def pose(self, msg):
        self.feedback = time.monotonic()
        q = msg.pose.orientation
        self.heading = degrees(atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))

    def joints(self, msg):
        for name, angle in zip(msg.name, msg.position):
            if name == 'swing_joint':
                self.swing = (degrees(angle)+180) % 360 - 180

    def grains(self, msg):
        if len(msg.data) == 4:
            _, a, b, other = msg.data
            self.counts = f'A 区  {a}       B 区  {b}       区外  {other}'

    def send(self, axes, locked):
        unlock = self.was_locked and not locked
        msg = Joy(axes=axes, buttons=[int(locked), int(unlock)])
        self.was_locked = locked
        msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(msg)


class Panel(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.held = set()
        self.locked = False
        self.gear = 2
        self.setMinimumWidth(300)
        self.setWindowTitle('ZX200  ·  仿真驾驶')
        self.setWindowFlag(Qt.WindowStaysOnTopHint)
        self.setFocusPolicy(Qt.StrongFocus)
        self.setStyleSheet("""
            QWidget { background:#16232e; color:#edf3f6; font:14px "Noto Sans CJK SC"; }
            QLabel#small { color:#b9ccd8; font-size:13px; }
            QLabel#title { color:#ffb458; font-size:17px; font-weight:bold; }
        """)
        layout = QGridLayout(self)
        layout.setContentsMargins(16, 12, 16, 14)
        layout.setSpacing(7)

        def label(text, row, col=0, span=5, style=''):
            item = QLabel(text)
            item.setObjectName(style)
            layout.addWidget(item, row, col, 1, span)
            return item

        label('ZX200   /   手动驾驶', 0, 0, 3, 'title')
        self.gear_text = label('', 0, 3, 2)
        self.status = label('', 1)
        self.caps = {}
        for row, (name, key1, action1, key2, action2) in enumerate(ROWS, 2):
            label(name, row, 0, 1, 'small')
            for col, key, action in [(1, key1, action1), (3, key2, action2)]:
                cap = label(key, row, col, 1)
                cap.setFixedSize(32, 26)
                cap.setAlignment(Qt.AlignCenter)
                self.caps[key] = cap
                label(action, row, col+1, 1)
        label('1 微调     2 标准     3 快速', 10, style='small')
        label('空格 急停     Enter 解锁', 11)
        self.angles = label('', 12, style='small')
        self.grains = label('', 13, style='small')
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(33)
        self.refresh()

    def ready(self):
        return time.monotonic()-self.node.feedback < .6

    def refresh(self):
        self.gear_text.setText(f'{self.gear} 挡  ·  {GEARS[self.gear]:.0%}')
        for key, cap in self.caps.items():
            colors = ('#ffc066', '#13212c') if key in self.held else ('#304455', '#eff6fa')
            cap.setStyleSheet('border-radius:5px; font-weight:bold; background:%s; color:%s' % colors)

    def keyPressEvent(self, event):
        if event.isAutoRepeat():
            return
        key = event.key()
        if key == Qt.Key_Space:
            self.locked = True
            self.stop()
        elif key in (Qt.Key_Return, Qt.Key_Enter):
            self.locked = False
            self.stop()
        elif Qt.Key_1 <= key <= Qt.Key_3:
            self.gear = key-Qt.Key_0
        elif key in KEYS and not self.locked and self.ready() and self.isActiveWindow():
            self.held.add(KEYS[key])
        self.refresh()

    def keyReleaseEvent(self, event):
        if not event.isAutoRepeat() and event.key() in KEYS:
            self.held.discard(KEYS[event.key()])
            self.refresh()
            self.publish()

    def changeEvent(self, event):
        if event.type() == QEvent.ActivationChange and not self.isActiveWindow():
            self.stop()
        super().changeEvent(event)

    def stop(self):
        self.held.clear()
        self.refresh()
        self.publish()

    def publish(self):
        if rclpy.ok():
            self.node.send(levers(self.held, self.gear), self.locked)

    def tick(self):
        if not rclpy.ok():
            self.close()
            return
        for _ in range(4):
            rclpy.spin_once(self.node, timeout_sec=0)
        if self.node.estop:
            self.node.estop = False
            self.locked = True
            self.stop()
        if self.locked:
            status, color = '已急停   ·   按 Enter 解锁', '#ff8880'
        elif not self.ready():
            status, color = '等待手动仿真运行', '#ffca78'
        elif not self.isActiveWindow():
            status, color = '已停控   ·   点击本窗口驾驶', '#ffca78'
        else:
            status, color = '控制中   ·   按住动作，松开停止', '#7fe2be'
        if self.held and (not self.ready() or not self.isActiveWindow()):
            self.stop()
        self.status.setText(f'<font color="{color}">●  {status}</font>')
        self.angles.setText(f'底盘航向  {self.node.heading:+.0f}°      相对回转  {self.node.swing:+.0f}°')
        self.grains.setText(self.node.counts)
        self.publish()

    def closeEvent(self, event):
        self.timer.stop()
        self.stop()
        super().closeEvent(event)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    app = QApplication([])
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: app.quit())
    node = Keyboard()
    panel = Panel(node)
    panel.adjustSize()
    panel.move(24, 70)
    panel.show()
    try:
        app.exec_()
    finally:
        panel.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
