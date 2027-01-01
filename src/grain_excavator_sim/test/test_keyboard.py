import os
from pathlib import Path
import sys
from time import monotonic

os.environ['QT_QPA_PLATFORM'] = 'offscreen'
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication, QWidget
from PyQt5.QtCore import Qt
import rclpy

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from excavator_keyboard import Panel, levers


def test_drive():
    assert levers({'↑'}, 2)[:2] == [.55, .55]
    assert levers({'↑', '←'}, 3)[:2] == [0, 1]
    assert levers({'←'}, 3)[:2] == [-1, 1]
    assert levers({'Z', 'E', '↓'}, 3)[:2] == [-1, 1]
    assert levers(set('AKSJ'), 3)[2:] == [1, -1, 1, 1]
    assert levers(set('DIWL'), 3)[2:] == [-1, 1, -1, -1]
    assert levers(set('↑↓ADSWIKJL'), 3) == [0]*6


def test_release_focus_and_stop():
    class Fake:
        heading = swing = 0
        feedback = monotonic()
        counts = ''
        def send(self, axes, locked):
            self.last = axes, locked

    app = QApplication.instance() or QApplication([])
    rclpy.init()
    node = Fake()
    panel = Panel(node)
    panel.timer.stop()
    other = QWidget()
    try:
        panel.show()
        panel.activateWindow()
        app.processEvents()
        QTest.keyPress(panel, Qt.Key_S)
        QTest.keyPress(panel, Qt.Key_J)
        QTest.keyRelease(panel, Qt.Key_S)
        assert node.last[0] == [0, 0, 0, 0, 0, .55]
        QTest.keyClick(panel, Qt.Key_Space)
        QTest.keyPress(panel, Qt.Key_Up)
        assert node.last == ([0]*6, True) and not panel.held
        QTest.keyClick(panel, Qt.Key_Return)
        QTest.keyPress(panel, Qt.Key_K)
        assert panel.held == {'K'}
        other.show()
        other.activateWindow()
        app.processEvents()
        assert node.last == ([0]*6, False) and not panel.held
    finally:
        other.close()
        panel.close()
        rclpy.shutdown()
