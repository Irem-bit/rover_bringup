#!/usr/bin/env python3
import math
import signal
import sys
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Int32
from PyQt5.QtWidgets import QApplication, QWidget, QGridLayout
from PyQt5.QtGui import QPainter, QPen, QColor, QFont
from PyQt5.QtCore import Qt, QTimer


class WheelWidget(QWidget):
    def __init__(self, title, center_angle=180, max_speed=64.0):
        super().__init__()
        self.title = title
        self.center_angle = center_angle
        self.max_speed = max_speed
        self._raw_angle = center_angle
        self._speed = 0
        self._dirty = True
        self.setMinimumSize(280, 240)

    @property
    def raw_angle(self):
        return self._raw_angle

    @raw_angle.setter
    def raw_angle(self, value):
        if value != self._raw_angle:
            self._raw_angle = value
            self._dirty = True

    @property
    def speed(self):
        return self._speed

    @speed.setter
    def speed(self, value):
        if value != self._speed:
            self._speed = value
            self._dirty = True

    def refresh_if_dirty(self):
        if self._dirty:
            self._dirty = False
            self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        w = self.width()
        h = self.height()

        painter.setPen(QPen(QColor(180, 180, 180), 1))
        painter.setBrush(Qt.white)
        painter.drawRect(2, 2, w - 4, h - 4)

        painter.setPen(Qt.black)
        painter.setFont(QFont('Sans', 11, QFont.Bold))
        painter.drawText(12, 24, self.title)

        bar_area_w = 85
        line_area_w = w - bar_area_w - 10
        cx = 10.0 + line_area_w / 2.0
        cy = 34.0 + (h - 68.0) / 2.0
        line_len = min(line_area_w, h - 80) * 0.38

        painter.setPen(QPen(QColor(200, 200, 200), 1, Qt.DashLine))
        painter.drawLine(int(cx - line_len), int(cy), int(cx + line_len), int(cy))
        painter.drawLine(int(cx), int(cy - line_len), int(cx), int(cy + line_len))

        deg = float(self.raw_angle - self.center_angle)
        rad = math.radians(deg)
        dx = line_len * math.sin(rad)
        dy = -line_len * math.cos(rad)

        painter.setPen(QPen(QColor(0, 120, 215), 4, Qt.SolidLine, Qt.RoundCap))
        painter.drawLine(int(cx - dx), int(cy - dy), int(cx + dx), int(cy + dy))

        painter.setBrush(QColor(220, 40, 40))
        painter.setPen(Qt.NoPen)
        painter.drawEllipse(int(cx + dx - 5), int(cy + dy - 5), 10, 10)

        painter.setPen(Qt.black)
        painter.setFont(QFont('Monospace', 10))
        painter.drawText(12, h - 12, f"Aci: {deg:+.0f}° ({self.raw_angle})")

        bar_w = 24
        bar_x = int(w - bar_area_w + 14)
        bar_top = 40
        bar_bottom = h - 40
        bar_h = max(30, bar_bottom - bar_top)
        bar_mid = bar_top + bar_h // 2

        painter.setBrush(QColor(240, 240, 240))
        painter.setPen(QPen(QColor(140, 140, 140), 1))
        painter.drawRect(bar_x, bar_top, bar_w, bar_h)

        ratio = max(-1.0, min(1.0, float(self.speed) / max(self.max_speed, 1.0)))
        fill_h = int(abs(ratio) * (bar_h / 2.0))

        if fill_h > 0:
            painter.setPen(Qt.NoPen)
            if ratio > 0:
                painter.setBrush(QColor(46, 160, 67))
                painter.drawRect(bar_x + 1, bar_mid - fill_h, bar_w - 2, fill_h)
            else:
                painter.setBrush(QColor(215, 60, 50))
                painter.drawRect(bar_x + 1, bar_mid, bar_w - 2, fill_h)

        painter.setPen(QPen(Qt.black, 2))
        painter.drawLine(bar_x - 3, bar_mid, bar_x + bar_w + 3, bar_mid)

        painter.setPen(QColor(90, 90, 90))
        painter.setFont(QFont('Monospace', 8))
        painter.drawText(bar_x + bar_w + 6, bar_top + 8, f"+{int(self.max_speed)}")
        painter.drawText(bar_x + bar_w + 6, bar_mid + 4, "0")
        painter.drawText(bar_x + bar_w + 6, bar_bottom, f"-{int(self.max_speed)}")

        painter.setPen(Qt.black)
        painter.setFont(QFont('Monospace', 10))
        painter.drawText(bar_x - 8, h - 12, f"Hiz: {self.speed}")


class WheelDashboardNode(Node):
    def __init__(self, widgets):
        super().__init__('wheel_dashboard')
        self.declare_parameter('center_angle', 180)
        self.declare_parameter('max_speed', 64.0)

        center_angle = self.get_parameter('center_angle').value
        max_speed = float(self.get_parameter('max_speed').value)

        self.widgets = widgets
        for w in self.widgets.values():
            w.center_angle = center_angle
            w.raw_angle = center_angle
            w.max_speed = max_speed
            w._dirty = True

        self.create_subscription(Int32, 'wheel_front_left_angle', self.fl_ang_cb, 10)
        self.create_subscription(Int32, 'wheel_front_right_angle', self.fr_ang_cb, 10)
        self.create_subscription(Int32, 'wheel_rear_left_angle', self.rl_ang_cb, 10)
        self.create_subscription(Int32, 'wheel_rear_right_angle', self.rr_ang_cb, 10)

        self.create_subscription(Int32, 'wheel_front_left_speed', self.fl_spd_cb, 10)
        self.create_subscription(Int32, 'wheel_front_right_speed', self.fr_spd_cb, 10)
        self.create_subscription(Int32, 'wheel_rear_left_speed', self.rl_spd_cb, 10)
        self.create_subscription(Int32, 'wheel_rear_right_speed', self.rr_spd_cb, 10)

    def fl_ang_cb(self, msg):
        self.widgets['front_left'].raw_angle = msg.data

    def fr_ang_cb(self, msg):
        self.widgets['front_right'].raw_angle = msg.data

    def rl_ang_cb(self, msg):
        self.widgets['rear_left'].raw_angle = msg.data

    def rr_ang_cb(self, msg):
        self.widgets['rear_right'].raw_angle = msg.data

    def fl_spd_cb(self, msg):
        self.widgets['front_left'].speed = msg.data

    def fr_spd_cb(self, msg):
        self.widgets['front_right'].speed = msg.data

    def rl_spd_cb(self, msg):
        self.widgets['rear_left'].speed = msg.data

    def rr_spd_cb(self, msg):
        self.widgets['rear_right'].speed = msg.data


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    app = QApplication(sys.argv)

    window = QWidget()
    window.setWindowTitle('Tekerlek Aci ve Hiz')
    layout = QGridLayout()

    widgets = {
        'front_left': WheelWidget('Sol On'),
        'front_right': WheelWidget('Sag On'),
        'rear_left': WheelWidget('Sol Arka'),
        'rear_right': WheelWidget('Sag Arka'),
    }

    layout.addWidget(widgets['front_left'], 0, 0)
    layout.addWidget(widgets['front_right'], 0, 1)
    layout.addWidget(widgets['rear_left'], 1, 0)
    layout.addWidget(widgets['rear_right'], 1, 1)

    window.setLayout(layout)
    window.resize(680, 560)

    node = WheelDashboardNode(widgets)

    def update_loop():
        for _ in range(10):
            if not rclpy.ok():
                break
            rclpy.spin_once(node, timeout_sec=0.0)
        for w in widgets.values():
            w.refresh_if_dirty()

    timer = QTimer()
    timer.timeout.connect(update_loop)
    timer.start(30)

    signal.signal(signal.SIGINT, lambda *_: app.quit())
    window.show()

    try:
        app.exec_()
    finally:
        timer.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()