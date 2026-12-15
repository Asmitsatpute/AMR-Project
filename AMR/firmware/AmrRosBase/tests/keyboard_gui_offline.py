#!/usr/bin/env python3
"""Offscreen keyboard safety test with fake publishers. No ROS init, Agent or hardware."""
import sys
import time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
import teleop_keyboard as keyboard
from PyQt5 import QtCore, QtGui, QtWidgets
from std_msgs.msg import String


class Pub:
    def __init__(self): self.messages = []
    def publish(self, value): self.messages.append(value)


class Node:
    def __init__(self): self.publishers = {}
    def create_publisher(self, message, topic, depth):
        self.publishers[topic] = Pub(); return self.publishers[topic]
    def create_subscription(self, *args): return None


class Window(keyboard.Keyboard):
    active = True
    def isActiveWindow(self): return self.active


def main():
    keyboard.rclpy.spin_once = lambda *args, **kwargs: None
    app = QtWidgets.QApplication([]); node = Node(); window = Window(node)
    window.tick()
    assert not window.arm.messages
    assert window.velocity.messages[-1].linear.x == 0
    window.arm_request()
    generation = window.arm_generation
    window.on_status(String(data='DISARMED: Explicit arm=false'))
    assert window.arm_generation == generation
    end = time.monotonic()+.25
    while time.monotonic() < end: app.processEvents(); time.sleep(.01)
    assert [m.data for m in window.arm.messages] == [False, True]
    window.on_status(String(data='ARMED_IDLE: fake acknowledgement'))
    window.keyPressEvent(QtGui.QKeyEvent(QtCore.QEvent.KeyPress, QtCore.Qt.Key_I, QtCore.Qt.NoModifier))
    window.tick(); assert window.velocity.messages[-1].linear.x == .1
    window.keyReleaseEvent(QtGui.QKeyEvent(QtCore.QEvent.KeyRelease, QtCore.Qt.Key_I, QtCore.Qt.NoModifier))
    assert not window.armed and window.velocity.messages[-1].linear.x == 0
    assert window.stop.messages[-1].data and not window.arm.messages[-1].data
    window.armed = True; window.key = QtCore.Qt.Key_J; window.active = False
    window.changeEvent(QtCore.QEvent(QtCore.QEvent.ActivationChange))
    assert not window.armed and window.key is None and window.stop.messages[-1].data
    window.timer.stop(); window.close()
    sticky_node = Node(); sticky = Window(sticky_node, sticky=True)
    sticky.tick(); assert not sticky.arm.messages and sticky.velocity.messages[-1].linear.x == 0
    sticky.keyPressEvent(QtGui.QKeyEvent(QtCore.QEvent.KeyPress, QtCore.Qt.Key_I, QtCore.Qt.NoModifier))
    sticky.tick(); assert sticky.velocity.messages[-1].linear.x == 0
    sticky.on_status(String(data='ARMED_IDLE: fake acknowledgement'))
    press = lambda key: sticky.keyPressEvent(QtGui.QKeyEvent(QtCore.QEvent.KeyPress, key, QtCore.Qt.NoModifier))
    release = lambda key: sticky.keyReleaseEvent(QtGui.QKeyEvent(QtCore.QEvent.KeyRelease, key, QtCore.Qt.NoModifier))
    press(QtCore.Qt.Key_I); release(QtCore.Qt.Key_I)
    for _ in range(20):
        sticky.tick(); assert sticky.velocity.messages[-1].linear.x == .1
    assert sticky.armed and sticky.key == QtCore.Qt.Key_I
    press(QtCore.Qt.Key_I); sticky.tick(); assert sticky.velocity.messages[-1].linear.x == .1
    press(QtCore.Qt.Key_J); assert not sticky.armed and sticky.key is None
    assert sticky.velocity.messages[-1].linear.x == 0
    for stop_key in (QtCore.Qt.Key_K, QtCore.Qt.Key_Space, QtCore.Qt.Key_Escape):
        sticky.on_status(String(data='ARMED_IDLE: fake acknowledgement'))
        press(QtCore.Qt.Key_I); press(stop_key); sticky.tick()
        assert not sticky.armed and sticky.velocity.messages[-1].linear.x == 0
    sticky.on_status(String(data='ARMED_IDLE: fake acknowledgement')); press(QtCore.Qt.Key_J)
    sticky.active = False; sticky.changeEvent(QtCore.QEvent(QtCore.QEvent.ActivationChange))
    assert not sticky.armed and sticky.key is None and sticky.stop.messages[-1].data
    sticky.active = True; sticky.on_status(String(data='ARMED_IDLE: fake acknowledgement'))
    press(QtCore.Qt.Key_I); sticky.on_status(String(data='ARM REJECTED: encoder fault'))
    sticky.tick(); assert not sticky.armed and sticky.velocity.messages[-1].linear.x == 0
    sticky.on_status(String(data='ARMED_IDLE: fake acknowledgement')); press(QtCore.Qt.Key_I)
    sticky.timer.stop(); sticky.close(); assert not sticky.armed and sticky.velocity.messages[-1].linear.x == 0
    print('PASS: fake publishers only; hold mode preserved; sticky release persists; startup zero/no arm, explicit handshake, repeated key, different-key STOP, K/Space/Escape, focus-loss/fault/close STOP')


if __name__ == '__main__': main()
