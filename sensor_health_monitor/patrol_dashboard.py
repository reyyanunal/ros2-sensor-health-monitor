import sys
import math
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from rcl_interfaces.srv import SetParameters
from PyQt5.QtWidgets import (QApplication, QWidget, QMainWindow, QHBoxLayout,
                             QVBoxLayout, QLabel, QPushButton, QTextEdit)
from PyQt5.QtGui import QPainter, QColor, QPen, QFont
from PyQt5.QtCore import Qt, QTimer, QPointF

COLORS = {'NORMAL': '#34D399', 'NOISE': '#FBBF24', 'WARNING': '#FBBF24',
          'SPIKE': '#F87171', 'FROZEN': '#F87171', 'DROPOUT': '#F87171',
          'INVALID_DATA': '#F87171', 'FAULT': '#F87171',
          'RECOVERY': '#60A5FA', 'WAITING': '#94A3B8'}


class DashboardNode(Node):
    def __init__(self):
        super().__init__('patrol_dashboard')
        self.scan = None
        self.status = 'WAITING'
        self.state = 'WAITING'
        self.speed = 0.0
        self.times = {}
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.create_subscription(String, '/sensor_status', self.on_status, 10)
        self.create_subscription(String, '/robot_state', self.on_state, 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_velocity, 10)
        self.client = self.create_client(SetParameters, '/virtual_lidar/set_parameters')

    def on_scan(self, msg):
        self.scan = msg
        self.times['scan'] = time.monotonic()

    def on_status(self, msg):
        self.status = msg.data
        self.times['status'] = time.monotonic()

    def on_state(self, msg):
        self.state = msg.data
        self.times['state'] = time.monotonic()

    def on_velocity(self, msg):
        self.speed = msg.linear.x
        self.times['velocity'] = time.monotonic()

    def fresh(self, key):
        return time.monotonic() - self.times.get(key, float('-inf')) < 0.5

    def set_mode(self, mode):
        if not self.client.service_is_ready():
            return None
        request = SetParameters.Request()
        request.parameters = [Parameter('fault_mode', value=mode).to_parameter_msg()]
        return self.client.call_async(request)


class PatrolMap(QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumSize(650, 500)
        self.waypoints = [(100, 100), (550, 100), (550, 400), (100, 400)]
        self.robot_x, self.robot_y = self.waypoints[0]
        self.robot_angle = 0.0
        self.target_index = 1
        self.completed_laps = 0
        self.speed = 0.0
        self.pixels_per_meter = 100
        self.scan = None
        self.sensor_status = 'WAITING'
        self.robot_state = 'WAITING'

    def move_robot(self, dt):
        if self.speed <= 0:
            return
        tx, ty = self.waypoints[self.target_index]
        dx, dy = tx - self.robot_x, ty - self.robot_y
        distance = math.hypot(dx, dy)
        step = self.speed * self.pixels_per_meter * dt
        if distance > 0:
            self.robot_angle = math.atan2(dy, dx)
        if distance <= step:
            self.robot_x, self.robot_y = tx, ty
            if self.target_index == 0:
                self.completed_laps += 1
            self.target_index = (self.target_index + 1) % len(self.waypoints)
        else:
            self.robot_x += step * dx / distance
            self.robot_y += step * dy / distance

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.scale(self.width() / 650, self.height() / 500)
        p.fillRect(0, 0, 650, 500, QColor('#101827'))
        p.setPen(QPen(QColor('#243247'), 1))
        for x in range(0, 650, 25):
            p.drawLine(x, 0, x, 500)
        for y in range(0, 500, 25):
            p.drawLine(0, y, 650, y)
        p.setPen(QPen(QColor('#22D3EE'), 2, Qt.DashLine))
        for i, (x, y) in enumerate(self.waypoints):
            tx, ty = self.waypoints[(i + 1) % 4]
            p.drawLine(x, y, tx, ty)
        p.setPen(QPen(QColor('#64748B'), 2))
        p.setBrush(QColor('#334155'))
        p.drawRoundedRect(220, 170, 210, 160, 10, 10)
        p.setPen(QColor('#CBD5E1'))
        p.setFont(QFont('Arial', 12))
        p.drawText(260, 245, 'ENDÜSTRİYEL')
        p.drawText(300, 270, 'TESİS')
        for i, (x, y) in enumerate(self.waypoints):
            active = i == self.target_index
            p.setPen(QPen(QColor('#FBBF24' if active else '#38BDF8'), 2))
            p.setBrush(QColor('#854D0E' if active else '#164E63'))
            p.drawEllipse(x - 14, y - 14, 28, 28)
            p.setPen(QColor('#FFFFFF'))
            p.drawText(x - 5, y + 5, 'ABCD'[i])
        self.draw_lidar(p)
        x, y = int(self.robot_x), int(self.robot_y)
        p.setPen(QPen(QColor('#FFFFFF'), 2))
        p.setBrush(QColor(COLORS.get(self.robot_state, '#94A3B8')))
        p.drawEllipse(x - 20, y - 20, 40, 40)
        p.setPen(QPen(QColor('#FFFFFF'), 3))
        p.drawLine(x, y, int(x + 17 * math.cos(self.robot_angle)),
                   int(y + 17 * math.sin(self.robot_angle)))
        p.setBrush(QColor('#FFFFFF'))
        p.drawEllipse(x - 4, y - 4, 8, 8)

    def draw_lidar(self, p):
        if self.scan is None:
            return
        color = QColor(COLORS.get(self.sensor_status, '#94A3B8'))
        color.setAlpha(90)
        for i, distance in enumerate(self.scan.ranges):
            if not math.isfinite(distance) or distance < 0:
                continue
            spike = distance > self.scan.range_max
            if i % 5 and not spike:
                continue
            angle = self.robot_angle - self.scan.angle_min - i * self.scan.angle_increment
            length = min(distance, 4.0) * 40  # Yalnizca gorsel olcek
            end = QPointF(self.robot_x + length * math.cos(angle),
                          self.robot_y + length * math.sin(angle))
            p.setPen(QPen(QColor('#FF3344'), 2) if spike else QPen(color, 1))
            p.drawLine(QPointF(self.robot_x, self.robot_y), end)


class PatrolDashboard(QMainWindow):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.previous_status = 'WAITING'
        self.previous_state = 'WAITING'
        self.previous_target = 1
        self.pending = None
        self.last_tick = time.monotonic()
        self.setWindowTitle('ROS 2 | Autonomous Patrol Control Station')
        self.resize(1200, 750)
        self.setStyleSheet('''
            QWidget {background-color:#0F172A;color:#E2E8F0;font-size:14px;}
            QLabel {padding:6px;}
            QTextEdit {background:#101827;border:1px solid #334155;
                       border-radius:6px;font-family:monospace;padding:8px;}
            QPushButton {padding:10px;border-radius:6px;font-weight:bold;color:white;}
            QPushButton:hover {border:2px solid white;}
            QPushButton:disabled {background:#475569;}
        ''')
        central = QWidget()
        self.setCentralWidget(central)
        layout = QVBoxLayout(central)
        header = QLabel('AUTONOMOUS PATROL | SENSOR HEALTH MONITOR')
        header.setStyleSheet('font-size:22px;font-weight:bold;color:#22D3EE;')
        layout.addWidget(header)
        content = QHBoxLayout()
        self.map = PatrolMap()
        content.addWidget(self.map, 3)
        panel = QVBoxLayout()
        title = QLabel('KONTROL İSTASYONU')
        title.setStyleSheet('font-size:18px;font-weight:bold;color:#22D3EE;')
        panel.addWidget(title)
        self.sensor_label = QLabel('Sensör: WAITING')
        self.robot_label = QLabel('Robot: WAITING')
        self.speed_label = QLabel('Hız: 0.00 m/s')
        self.target_label = QLabel('Hedef: B')
        self.lap_label = QLabel('Tamamlanan tur: 0')
        self.scan_label = QLabel('Ölçüm sayısı: 0')
        for label in (self.sensor_label, self.robot_label, self.speed_label,
                      self.target_label, self.lap_label, self.scan_label):
            panel.addWidget(label)
        panel.addWidget(QLabel('ARIZA SİMÜLASYONU'))
        self.buttons = []
        for mode, color in [('normal', '#047857'), ('noise', '#B45309'),
                            ('spike', '#B91C1C'), ('frozen', '#7C3AED'),
                            ('dropout', '#475569')]:
            button = QPushButton(mode.upper())
            button.setStyleSheet(f'background-color:{color};')
            button.clicked.connect(lambda checked, m=mode: self.change_mode(m))
            panel.addWidget(button)
            self.buttons.append(button)
        panel.addStretch()
        content.addLayout(panel, 1)
        layout.addLayout(content, 1)
        layout.addWidget(QLabel('OLAY GÜNLÜĞÜ'))
        self.log = QTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumHeight(130)
        self.log.document().setMaximumBlockCount(200)
        layout.addWidget(self.log)
        self.add_log('Kontrol istasyonu başlatıldı.')
        self.ros_timer = QTimer(self)
        self.ros_timer.timeout.connect(self.process_ros)
        self.ros_timer.start(10)
        self.sim_timer = QTimer(self)
        self.sim_timer.timeout.connect(self.update_simulation)
        self.sim_timer.start(50)

    def add_log(self, text):
        self.log.append(f'[{datetime.now():%H:%M:%S}] {text}')

    def change_mode(self, mode):
        if self.pending is not None:
            return
        self.pending = self.node.set_mode(mode)
        if self.pending is None:
            self.add_log('Sanal LiDAR bağlantısı yok.')
            return
        self.requested_mode = mode
        self.request_time = time.monotonic()
        for button in self.buttons:
            button.setEnabled(False)

    def process_ros(self):
        if not rclpy.ok():
            self.close()
            return
        for _ in range(4):
            rclpy.spin_once(self.node, timeout_sec=0)
        if self.pending is None:
            return
        if self.pending.done():
            try:
                results = self.pending.result().results
                ok = bool(results) and all(r.successful for r in results)
                self.add_log('Arıza modu değiştirildi: ' + self.requested_mode.upper()
                             if ok else 'Parametre değişikliği reddedildi.')
            except Exception:
                self.add_log('Parametre servisi hatası.')
        elif time.monotonic() - self.request_time > 3.0:
            self.pending.cancel()
            self.add_log('Parametre servisi zaman aşımı.')
        else:
            return
        self.pending = None
        for button in self.buttons:
            button.setEnabled(True)

    def update_simulation(self):
        now = time.monotonic()
        dt = min(now - self.last_tick, 0.1)
        self.last_tick = now
        node = self.node
        status = node.status if node.fresh('status') else 'WAITING'
        connected = node.fresh('state') and node.fresh('velocity')
        state = node.state if connected else 'WAITING'
        self.map.sensor_status = status
        self.map.robot_state = state
        self.map.scan = node.scan if node.fresh('scan') else None
        # Arayuz hiz uretmez; ROS 2 hiz komutunu uygular.
        # Baglanti kesilirse eski hiz komutuyla hareket etmez.
        self.map.speed = (node.speed if connected and state in ('NORMAL', 'WARNING')
                          and math.isfinite(node.speed) else 0.0)
        self.map.move_robot(dt)
        self.map.update()
        for label, prefix, value in [(self.sensor_label, 'Sensör', status),
                                     (self.robot_label, 'Robot', state)]:
            label.setText(f'{prefix}: {value}')
            label.setStyleSheet(f'color:{COLORS.get(value, "#94A3B8")};font-weight:bold;')
        self.speed_label.setText(f'Hız: {self.map.speed:.2f} m/s')
        self.target_label.setText(f'Hedef: {"ABCD"[self.map.target_index]}')
        self.lap_label.setText(f'Tamamlanan tur: {self.map.completed_laps}')
        count = len(self.map.scan.ranges) if self.map.scan is not None else 0
        self.scan_label.setText(f'Ölçüm sayısı: {count}')
        if status != self.previous_status:
            self.add_log(f'Sensör: {self.previous_status} -> {status}')
            self.previous_status = status
        if state != self.previous_state:
            self.add_log(f'Robot: {self.previous_state} -> {state}')
            self.previous_state = state
        if self.map.target_index != self.previous_target:
            self.add_log(f'{"ABCD"[self.previous_target]} kontrol noktasına ulaşıldı.')
            self.previous_target = self.map.target_index


def main():
    rclpy.init()
    app = QApplication(sys.argv)
    node = DashboardNode()
    window = PatrolDashboard(node)
    window.show()
    try:
        app.exec_()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
