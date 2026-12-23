"""ROS 2 Humble + Gazebo: 2D telemetry/control dashboard (PyQt5)."""
import math
import sys
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.srv import SetParameters
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Float32

from PyQt5.QtCore import Qt, QTimer, QPointF
from PyQt5.QtGui import QColor, QFont, QPainter, QPen
from PyQt5.QtWidgets import (QApplication, QHBoxLayout, QLabel, QMainWindow,
                             QPushButton, QTextEdit, QVBoxLayout, QWidget)

COLORS = {
    'NORMAL': '#34D399', 'NOISE': '#FBBF24', 'WARNING': '#FBBF24',
    'SPIKE': '#F87171', 'FROZEN': '#F87171', 'DROPOUT': '#F87171',
    'INVALID_DATA': '#F87171', 'FAULT': '#F87171',
    'RECOVERY': '#60A5FA', 'WAITING': '#94A3B8',
    'INSUFFICIENT_DATA': '#FBBF24', 'STOPPED': '#F87171'
}


class DashboardNode(Node):
    def __init__(self):
        super().__init__('patrol_dashboard')
        self.scan = None
        self.sensor_status = 'WAITING'
        self.robot_state = 'WAITING'
        self.patrol_status = 'WAITING'
        self.speed_command = 0.0
        self.speed_limit = 0.0
        self.noise_score = float('nan')
        self.pose = None
        self.actual_speed = 0.0
        self.last_seen = {}

        self.create_subscription(LaserScan, '/scan', self.on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(String, '/sensor_status', self.on_sensor, 10)
        self.create_subscription(String, '/robot_state', self.on_robot, 10)
        self.create_subscription(String, '/patrol_status', self.on_patrol, 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Twist, '/patrol_speed_limit', self.on_limit, 10)
        self.create_subscription(Float32, '/sensor_noise', self.on_noise, 10)
        self.client = self.create_client(SetParameters,
                                         '/fault_injector/set_parameters')

    def mark(self, name):
        self.last_seen[name] = time.monotonic()

    def fresh(self, name, limit=1.0):
        return time.monotonic() - self.last_seen.get(name, -1e10) < limit

    def on_scan(self, msg):
        self.scan = msg
        self.mark('scan')

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        sin_y = 2.0 * (q.w * q.z + q.x * q.y)
        cos_y = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.pose = (p.x, p.y, math.atan2(sin_y, cos_y))
        self.actual_speed = msg.twist.twist.linear.x
        self.mark('odom')

    def on_sensor(self, msg):
        self.sensor_status = msg.data
        self.mark('sensor')

    def on_robot(self, msg):
        self.robot_state = msg.data
        self.mark('robot')

    def on_patrol(self, msg):
        self.patrol_status = msg.data
        self.mark('patrol')

    def on_cmd(self, msg):
        self.speed_command = msg.linear.x
        self.mark('cmd')

    def on_limit(self, msg):
        self.speed_limit = msg.linear.x
        self.mark('limit')

    def on_noise(self, msg):
        self.noise_score = msg.data
        self.mark('noise')

    def set_mode(self, mode):
        if not self.client.service_is_ready():
            return None
        req = SetParameters.Request()
        req.parameters = [Parameter('fault_mode', value=mode).to_parameter_msg()]
        return self.client.call_async(req)


class PatrolMap(QWidget):
    """Top-down sketch; follows /odom, never simulates its own movement."""
    def __init__(self):
        super().__init__()
        self.setMinimumSize(650, 500)
        self.origin = None
        self.waypoints = [(200, 350), (410, 350), (410, 140), (200, 140)]
        self.target_index = 0
        self.completed_laps = 0
        self._near_target = False
        self.robot_x, self.robot_y = 200.0, 350.0
        self.robot_angle = 0.0
        self.scan = None
        self.sensor_status = 'WAITING'
        self.robot_state = 'WAITING'

    def update_pose(self, pose):
        if pose is None:
            return
        x, y, yaw = pose
        if self.origin is None:
            self.origin = (x, y)
        dx, dy = x - self.origin[0], y - self.origin[1]
        # Gazebo frame: +y upwards; widget coordinates: +y downwards.
        self.robot_x = 200 + 300 * dx
        self.robot_y = 350 - 300 * dy
        self.robot_angle = yaw

        tx, ty = self.waypoints[self.target_index]
        distance_pixels = math.hypot(self.robot_x - tx, self.robot_y - ty)
        if distance_pixels < 42 and not self._near_target:
            self._near_target = True
            self.target_index = (self.target_index + 1) % 4
            if self.target_index == 0:
                self.completed_laps += 1
        elif distance_pixels > 60:
            self._near_target = False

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
        p.setFont(QFont('Arial', 10))
        p.setPen(QColor('#94A3B8'))
        p.drawText(15, 22, 'Gazebo /odom - ustten gorunum (sema)')
        p.setPen(QPen(QColor('#22D3EE'), 2, Qt.DashLine))
        for i, (x, y) in enumerate(self.waypoints):
            tx, ty = self.waypoints[(i + 1) % 4]
            p.drawLine(x, y, tx, ty)
        for i, (x, y) in enumerate(self.waypoints):
            active = i == self.target_index
            p.setPen(QPen(QColor('#FBBF24' if active else '#38BDF8'), 2))
            p.setBrush(QColor('#854D0E' if active else '#164E63'))
            p.drawEllipse(x - 14, y - 14, 28, 28)
            p.setPen(QColor('#FFFFFF'))
            p.drawText(x - 5, y + 5, 'ABCD'[i])
        self.draw_lidar(p)
        x, y = self.robot_x, self.robot_y
        p.setPen(QPen(QColor('#FFFFFF'), 2))
        p.setBrush(QColor(COLORS.get(self.robot_state, '#94A3B8')))
        p.drawEllipse(QPointF(x, y), 19, 19)
        p.setPen(QPen(QColor('#FFFFFF'), 3))
        p.drawLine(QPointF(x, y),
                   QPointF(x + 18 * math.cos(self.robot_angle),
                           y - 18 * math.sin(self.robot_angle)))
        p.end()

    def draw_lidar(self, p):
        if self.scan is None:
            return
        normal_color = QColor(COLORS.get(self.sensor_status, '#94A3B8'))
        normal_color.setAlpha(95)
        for i, d in enumerate(self.scan.ranges):
            if not math.isfinite(d) or d < 0:
                continue
            spike = d > self.scan.range_max
            if i % 8 and not spike:
                continue
            angle = self.robot_angle + self.scan.angle_min + i * self.scan.angle_increment
            length = min(d, 1.5) * 105  # Visual scale, not a Gazebo map.
            p.setPen(QPen(QColor('#FF3344'), 2) if spike else QPen(normal_color, 1))
            p.drawLine(QPointF(self.robot_x, self.robot_y),
                       QPointF(self.robot_x + length * math.cos(angle),
                               self.robot_y - length * math.sin(angle)))


class PatrolDashboard(QMainWindow):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.previous_sensor = 'WAITING'
        self.previous_robot = 'WAITING'
        self.previous_target = 0
        self.pending = None
        self.setWindowTitle('ROS 2 | Gazebo Autonomous Patrol Control Station')
        self.resize(1150, 760)
        self.setStyleSheet('''
            QWidget {background-color:#0F172A;color:#E2E8F0;font-size:14px;}
            QLabel {padding:6px;}
            QTextEdit {background:#101827;border:1px solid #334155;
                       border-radius:6px;font-family:monospace;padding:8px;}
            QPushButton {padding:9px;border-radius:6px;font-weight:bold;color:white;}
            QPushButton:hover {border:2px solid white;}
            QPushButton:disabled {background:#475569;}
        ''')
        central = QWidget()
        self.setCentralWidget(central)
        layout = QVBoxLayout(central)
        title = QLabel('GAZEBO AUTONOMOUS PATROL | SENSOR HEALTH MONITOR')
        title.setStyleSheet('font-size:20px;font-weight:bold;color:#22D3EE;')
        layout.addWidget(title)
        content = QHBoxLayout()
        self.map = PatrolMap()
        content.addWidget(self.map, 3)
        panel = QVBoxLayout()
        header = QLabel('KONTROL ISTASYONU')
        header.setStyleSheet('font-size:18px;font-weight:bold;color:#22D3EE;')
        panel.addWidget(header)
        self.sensor_label = QLabel('Sensor: WAITING')
        self.robot_label = QLabel('Robot: WAITING')
        self.patrol_label = QLabel('Devriye: WAITING')
        self.speed_label = QLabel('Hiz: 0.00 m/s')
        self.limit_label = QLabel('Hiz siniri: 0.00 m/s')
        self.target_label = QLabel('Hedef: A (tahmini)')
        self.lap_label = QLabel('Gosterilen tur: 0 (tahmini)')
        self.scan_label = QLabel('LiDAR olcum sayisi: 0')
        self.noise_label = QLabel('Yerel sapma: --')
        self.pose_label = QLabel('Konum: baglanti bekleniyor')
        for label in (self.sensor_label, self.robot_label, self.patrol_label,
                      self.speed_label, self.limit_label, self.target_label,
                      self.lap_label, self.scan_label, self.noise_label,
                      self.pose_label):
            panel.addWidget(label)
        panel.addWidget(QLabel('ARIZA SIMULASYONU'))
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
        layout.addWidget(QLabel('OLAY GUNLUGU'))
        self.log = QTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumHeight(130)
        self.log.document().setMaximumBlockCount(200)
        layout.addWidget(self.log)
        self.add_log('Gazebo kontrol istasyonu baslatildi.')
        timer = QTimer(self)
        timer.timeout.connect(self.update_dashboard)
        timer.start(50)
        self.timer = timer

    def add_log(self, text):
        self.log.append(f'[{datetime.now():%H:%M:%S}] {text}')

    def change_mode(self, mode):
        if self.pending is not None:
            return
        future = self.node.set_mode(mode)
        if future is None:
            self.add_log('Fault Injector parametre servisine baglanilamadi.')
            return
        self.pending = future
        self.requested_mode = mode
        self.request_time = time.monotonic()
        for button in self.buttons:
            button.setEnabled(False)

    def poll_pending(self):
        if self.pending is None:
            return
        if self.pending.done():
            try:
                results = self.pending.result().results
                ok = bool(results) and all(item.successful for item in results)
                self.add_log(('Ariza modu: ' + self.requested_mode.upper())
                             if ok else 'Parametre degisikligi reddedildi.')
            except Exception as exc:
                self.add_log(f'Parametre servisi hatasi: {exc}')
        elif time.monotonic() - self.request_time > 3:
            self.pending.cancel()
            self.add_log('Parametre servisi zaman asimi.')
        else:
            return
        self.pending = None
        for button in self.buttons:
            button.setEnabled(True)

    def update_dashboard(self):
        if not rclpy.ok():
            self.close()
            return
        for _ in range(8):
            rclpy.spin_once(self.node, timeout_sec=0)
        self.poll_pending()
        node = self.node
        sensor = node.sensor_status if node.fresh('sensor') else 'WAITING'
        robot = node.robot_state if node.fresh('robot') else 'WAITING'
        patrol = node.patrol_status if node.fresh('patrol') else 'WAITING'
        pose = node.pose if node.fresh('odom') else None
        self.map.sensor_status = sensor
        self.map.robot_state = robot
        self.map.scan = node.scan if node.fresh('scan') else None
        self.map.update_pose(pose)
        self.map.update()
        for label, prefix, value in ((self.sensor_label, 'Sensor', sensor),
                                      (self.robot_label, 'Robot', robot)):
            label.setText(f'{prefix}: {value}')
            label.setStyleSheet('font-weight:bold;color:' +
                                COLORS.get(value, '#94A3B8') + ';')
        self.patrol_label.setText(f'Devriye: {patrol}')
        self.speed_label.setText(
            f'Odometri hizi: {node.actual_speed:.2f} m/s' if pose else 'Odometri hizi: --')
        self.limit_label.setText('Hiz siniri: ' +
                                 (f'{node.speed_limit:.2f} m/s' if node.fresh('limit') else '--'))
        self.target_label.setText(f'Hedef: {"ABCD"[self.map.target_index]} (tahmini)')
        self.lap_label.setText(f'Gosterilen tur: {self.map.completed_laps} (tahmini)')
        self.scan_label.setText('LiDAR olcum sayisi: ' +
                                str(len(self.map.scan.ranges) if self.map.scan else 0))
        self.noise_label.setText('Yerel sapma: ' +
                                  (f'{node.noise_score:.4f} m' if node.fresh('noise') and
                                   math.isfinite(node.noise_score) else 'hesaplanamadi'))
        if pose:
            self.pose_label.setText(f'Konum: X={pose[0]:.2f} Y={pose[1]:.2f}')
        else:
            self.pose_label.setText('Konum: baglanti yok')
        if sensor != self.previous_sensor:
            self.add_log(f'Sensor: {self.previous_sensor} -> {sensor}')
            self.previous_sensor = sensor
        if robot != self.previous_robot:
            self.add_log(f'Robot: {self.previous_robot} -> {robot}')
            self.previous_robot = robot
        if self.map.target_index != self.previous_target:
            self.add_log('Harita hedef tahmini: ' + 'ABCD'[self.map.target_index])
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
