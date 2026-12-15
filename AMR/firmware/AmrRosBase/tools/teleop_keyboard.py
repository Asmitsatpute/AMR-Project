#!/usr/bin/env python3
"""Focus-aware ROS2 keyboard window. Explicit arm, key-release stop. Uses existing teleop_bridge.py."""
import sys
import time
import rclpy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String
from PyQt5 import QtCore, QtWidgets

# Native key-release events avoid dependence on terminal autorepeat/key-timeout support.
KEYS = {QtCore.Qt.Key_I: (.1, 0.), QtCore.Qt.Key_Up: (.1, 0.),
        QtCore.Qt.Key_U: (.1, .3), QtCore.Qt.Key_O: (.1, -.3),
        QtCore.Qt.Key_J: (0., .3), QtCore.Qt.Key_Left: (0., .3),
        QtCore.Qt.Key_L: (0., -.3), QtCore.Qt.Key_Right: (0., -.3)}


class Keyboard(QtWidgets.QWidget):
    def __init__(self, node, sticky=False):
        super().__init__()
        self.sticky = sticky
        self.node = node
        self.velocity = node.create_publisher(Twist, '/cmd_vel', 1)
        self.arm = node.create_publisher(Bool, '/amr/teleop/arm', 1)
        self.stop = node.create_publisher(Bool, '/amr/teleop/stop', 1)
        self.status_subscription = node.create_subscription(String, '/amr/teleop/status', self.on_status, 10)
        self.key = None
        self.armed = False
        self.arm_generation = 0
        self.pending_arm = False
        self.latest_status = 0.
        self.setWindowTitle('AMR ROS2 Keyboard — explicit ARM / ' +
                            ('STICKY: Space/K stops' if sticky else 'release stops'))
        self.setFocusPolicy(QtCore.Qt.StrongFocus)
        layout = QtWidgets.QVBoxLayout(self)
        layout.addWidget(QtWidgets.QLabel('WHEELS-RAISED COMMISSIONING ONLY\nPhysical power disconnect must remain ready.'))
        self.label = QtWidgets.QLabel('DISARMED. Waiting for bridge; no motion on startup.')
        self.label.setWordWrap(True); layout.addWidget(self.label)
        action = 'TAP' if sticky else 'HOLD'
        stops = ('3. Key release DOES NOT STOP. Space/K/Escape, focus loss or STOP: stop/disarm.\n'
                 if sticky else '3. RELEASE key, Space/K, focus loss or STOP: stop/disarm.\n')
        layout.addWidget(QtWidgets.QLabel('1. Click ARM, wait for ARMED_IDLE.\n'
                                         '2. ' + action + ' I / Up: forward; J / Left: turn left; L / Right: turn right.\n'
                                         '   U/O: forward arcs. No reverse translation.\n' + stops +
                                         'Different direction key stops; rearm explicitly for another segment.\n'
                                         'Keep this window focused. Never leave a sticky command unattended.'))
        arm_button = QtWidgets.QPushButton('ARM — no motion until a NEW direction key')
        arm_button.clicked.connect(self.arm_request); layout.addWidget(arm_button)
        stop_button = QtWidgets.QPushButton('STOP / DISARM')
        stop_button.clicked.connect(self.halt); layout.addWidget(stop_button)
        # Buttons must not consume arrow keys used for motion.
        arm_button.setFocusPolicy(QtCore.Qt.NoFocus); stop_button.setFocusPolicy(QtCore.Qt.NoFocus)
        self.resize(680, 290)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick); self.timer.start(50)

    def zero(self):
        self.velocity.publish(Twist())

    def halt(self):
        self.arm_generation += 1; self.pending_arm = False; self.key = None; self.armed = False
        self.zero(); self.stop.publish(Bool(data=True)); self.arm.publish(Bool(data=False))
        self.label.setText('STOP requested. Check encoder window for DISARMED/PWM0; disable/coast is not a brake.')

    def arm_request(self):
        self.key = None; self.armed = False; self.arm_generation += 1; self.pending_arm = True
        generation = self.arm_generation
        self.zero(); self.arm.publish(Bool(data=False))
        self.label.setText('ARM requested: remain stationary and wait for bridge acknowledgement.')
        def rising_edge():
            if generation == self.arm_generation and self.isActiveWindow():
                self.arm.publish(Bool(data=True))
        QtCore.QTimer.singleShot(150, rising_edge)
        self.setFocus()

    def on_status(self, msg):
        self.latest_status = time.monotonic()
        self.label.setText(msg.data)
        if msg.data.startswith('ARMED_IDLE:'):
            self.armed = True; self.pending_arm = False
        elif msg.data.startswith(('DISARMED:', 'ARM REJECTED:', 'BLOCKED:', 'WAITING:', 'IDLE:')):
            self.armed = False; self.key = None
            expected_false_ack = self.pending_arm and msg.data == 'DISARMED: Explicit arm=false'
            if not expected_false_ack:
                self.pending_arm = False; self.arm_generation += 1

    def tick(self):
        rclpy.spin_once(self.node, timeout_sec=0)
        # Status is event-based, not a heartbeat; bridge itself enforces telemetry freshness.
        if self.armed and self.key in KEYS and self.isActiveWindow():
            msg = Twist(); msg.linear.x, msg.angular.z = KEYS[self.key]
            self.velocity.publish(msg)
        else:
            self.zero()

    def keyPressEvent(self, event):
        if event.isAutoRepeat(): return
        if event.key() in (QtCore.Qt.Key_Space, QtCore.Qt.Key_K, QtCore.Qt.Key_Escape):
            self.halt(); return
        if event.key() in KEYS:
            if self.armed:
                if self.key is not None and self.key != event.key():
                    self.halt() # Do not change direction while another motion key is held.
                else: self.key = event.key()
            event.accept(); return
        super().keyPressEvent(event)

    def keyReleaseEvent(self, event):
        if event.isAutoRepeat(): return
        if event.key() == self.key:
            if not self.sticky:
                self.halt()
            event.accept(); return
        super().keyReleaseEvent(event)

    def changeEvent(self, event):
        if event.type() == QtCore.QEvent.ActivationChange and not self.isActiveWindow():
            if hasattr(self, 'velocity'): self.halt()
        super().changeEvent(event)

    def closeEvent(self, event):
        self.halt(); event.accept()


def main(sticky=False):
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    app = QtWidgets.QApplication(sys.argv)
    node = rclpy.create_node('amr_focus_keyboard')
    window = Keyboard(node, sticky=sticky); window.show()
    try: app.exec_()
    finally:
        if rclpy.ok():
            window.halt()
            for _ in range(5): rclpy.spin_once(node, timeout_sec=.02)
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


def sticky_main():
    """Explicit sticky variant; hold-to-drive remains the default entry point."""
    main(sticky=True)


if __name__ == '__main__': main()
