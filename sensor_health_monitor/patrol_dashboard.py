import sys
import math
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from rcl_interfaces.srv import SetParameters

from PyQt5.QtWidgets import (
    QApplication, QWidget, QMainWindow,
    QHBoxLayout, QVBoxLayout, QLabel,
    QPushButton, QTextEdit, QFrame
)

from PyQt5.QtGui import QPainter, QColor, QPen, QFont
from PyQt5.QtCore import Qt, QTimer, QPointF


# Sensor durum renkleri
STATUS_COLORS = {
    'NORMAL': '#34D399',
    'NOISE': '#FBBF24',
    'SPIKE': '#F87171',
    'FROZEN': '#F87171',
    'DROPOUT': '#F87171',
    'WAITING': '#94A3B8',
    'INVALID_DATA': '#F87171'
}


# ROS 2 haberlesme sinifi
class DashboardNode(Node):

    def __init__(self):
        super().__init__('patrol_dashboard')

        self.ranges = []
        self.angle_min = 0.0
        self.angle_increment = 0.0

        self.sensor_status = 'WAITING'

        self.last_scan_time = None
        self.last_status_time = None

        self.scan_subscriber = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        self.status_subscriber = self.create_subscription(
            String,
            '/sensor_status',
            self.status_callback,
            10
        )

        self.parameter_client = self.create_client(
            SetParameters,
            '/virtual_lidar/set_parameters'
        )

    def scan_callback(self, msg):

        self.ranges = list(msg.ranges)
        self.angle_min = msg.angle_min
        self.angle_increment = msg.angle_increment
        self.last_scan_time = time.monotonic()

    def status_callback(self, msg):

        self.sensor_status = msg.data
        self.last_status_time = time.monotonic()

    def set_fault_mode(self, mode):

        if not self.parameter_client.service_is_ready():
            return None

        request = SetParameters.Request()

        parameter = Parameter(
            'fault_mode',
            value=mode
        )

        request.parameters = [
            parameter.to_parameter_msg()
        ]

        return self.parameter_client.call_async(request)


# Harita ve robot simulasyonu
class PatrolMap(QWidget):

    def __init__(self):
        super().__init__()

        self.setMinimumSize(650, 500)

        self.waypoints = [
            (100, 100),
            (550, 100),
            (550, 400),
            (100, 400)
        ]

        self.robot_x = 100
        self.robot_y = 100
        self.robot_angle = 0.0

        self.target_index = 1
        self.completed_laps = 0

        self.speed = 0.40
        self.pixels_per_meter = 100

        self.ranges = []
        self.angle_min = 0.0
        self.angle_increment = 0.0

        self.sensor_status = 'WAITING'

    def paintEvent(self, event):

        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        painter.scale(
            self.width() / 650,
            self.height() / 500
        )

        painter.fillRect(
            0, 0, 650, 500,
            QColor('#101827')
        )

        self.draw_grid(painter)
        self.draw_route(painter)
        self.draw_building(painter)
        self.draw_waypoints(painter)
        self.draw_lidar(painter)
        self.draw_robot(painter)

    def draw_grid(self, painter):

        painter.setPen(
            QPen(QColor('#243247'), 1)
        )

        for x in range(0, 650, 25):
            painter.drawLine(x, 0, x, 500)

        for y in range(0, 500, 25):
            painter.drawLine(0, y, 650, y)

    def draw_route(self, painter):

        painter.setPen(
            QPen(QColor('#22D3EE'), 2, Qt.DashLine)
        )

        for i in range(len(self.waypoints)):

            x1, y1 = self.waypoints[i]

            x2, y2 = self.waypoints[
                (i + 1) % len(self.waypoints)
            ]

            painter.drawLine(x1, y1, x2, y2)

    def draw_building(self, painter):

        painter.setPen(
            QPen(QColor('#64748B'), 2)
        )

        painter.setBrush(QColor('#334155'))

        painter.drawRoundedRect(
            220, 170, 210, 160, 10, 10
        )

        painter.setPen(QColor('#CBD5E1'))
        painter.setFont(QFont('Arial', 12))

        painter.drawText(
            260, 245, 'ENDÜSTRİYEL'
        )

        painter.drawText(
            300, 270, 'TESİS'
        )

    def draw_waypoints(self, painter):

        names = ['A', 'B', 'C', 'D']

        for i, (x, y) in enumerate(self.waypoints):

            if i == self.target_index:

                painter.setPen(
                    QPen(QColor('#FBBF24'), 2)
                )

                painter.setBrush(
                    QColor('#854D0E')
                )

            else:

                painter.setPen(
                    QPen(QColor('#38BDF8'), 2)
                )

                painter.setBrush(
                    QColor('#164E63')
                )

            painter.drawEllipse(
                x - 14, y - 14, 28, 28
            )

            painter.setPen(QColor('#FFFFFF'))
            painter.setFont(QFont('Arial', 11))

            painter.drawText(
                x - 5, y + 5, names[i]
            )

    # Canli LiDAR isinlari
    def draw_lidar(self, painter):

        if not self.ranges:
            return

        color = QColor(
            STATUS_COLORS.get(
                self.sensor_status,
                '#94A3B8'
            )
        )

        color.setAlpha(90)

        painter.setPen(QPen(color, 1))

        # Gorsel karmasayi azaltmak icin
        # her 5 olcumden biri ciziliyor.
        for i in range(0, len(self.ranges)):

            distance = self.ranges[i]

            if not math.isfinite(distance):
                continue

            if distance < 0:
                continue

            # Hatalı olcumleri ozellikle goster
            is_spike = distance > 3.5

            if i % 5 != 0 and not is_spike:
                continue

            angle = (
                self.robot_angle
                - self.angle_min
                - i * self.angle_increment
            )

            # Isinlar icin gorsel olcek
            length = min(distance, 4.0) * 40

            end_x = (
                self.robot_x
                + length * math.cos(angle)
            )

            end_y = (
                self.robot_y
                + length * math.sin(angle)
            )

            if is_spike:

                painter.setPen(
                    QPen(QColor('#FF3344'), 2)
                )

            else:

                painter.setPen(QPen(color, 1))

            painter.drawLine(
                QPointF(self.robot_x, self.robot_y),
                QPointF(end_x, end_y)
            )

    def draw_robot(self, painter):

        x = int(self.robot_x)
        y = int(self.robot_y)

        painter.setPen(
            QPen(QColor('#FFFFFF'), 2)
        )

        painter.setBrush(QColor('#14B8A6'))

        painter.drawEllipse(
            x - 20, y - 20, 40, 40
        )

        painter.setPen(
            QPen(QColor('#FFFFFF'), 3)
        )

        end_x = x + 17 * math.cos(self.robot_angle)
        end_y = y + 17 * math.sin(self.robot_angle)

        painter.drawLine(
            x, y, int(end_x), int(end_y)
        )

        painter.setBrush(QColor('#FFFFFF'))

        painter.drawEllipse(
            x - 4, y - 4, 8, 8
        )

    # Otonom devriye algoritmasi
    def move_robot(self):

        if self.speed <= 0:
            return

        target_x, target_y = self.waypoints[
            self.target_index
        ]

        dx = target_x - self.robot_x
        dy = target_y - self.robot_y

        distance = math.hypot(dx, dy)

        step = (
            self.speed
            * self.pixels_per_meter
            * 0.05
        )

        if distance > 0:
            self.robot_angle = math.atan2(dy, dx)

        if distance <= step:

            self.robot_x = target_x
            self.robot_y = target_y

            if self.target_index == 0:
                self.completed_laps += 1

            self.target_index = (
                self.target_index + 1
            ) % len(self.waypoints)

        else:

            self.robot_x += step * dx / distance
            self.robot_y += step * dy / distance


# Ana kontrol paneli
class PatrolDashboard(QMainWindow):

    def __init__(self, ros_node):
        super().__init__()

        self.ros_node = ros_node

        self.previous_status = 'WAITING'
        self.previous_target = 1

        self.pending_request = None
        self.requested_mode = None
        self.request_time = None

        self.setWindowTitle(
            'ROS 2 | Autonomous Patrol Control Station'
        )

        self.resize(1200, 750)

        self.setStyleSheet("""
            QWidget {
                background-color: #0F172A;
                color: #E2E8F0;
                font-size: 14px;
            }

            QLabel {
                padding: 6px;
            }

            QTextEdit {
                background-color: #101827;
                border: 1px solid #334155;
                border-radius: 6px;
                font-family: monospace;
                font-size: 12px;
                padding: 8px;
            }

            QPushButton {
                padding: 10px;
                border-radius: 6px;
                font-weight: bold;
                color: white;
            }

            QPushButton:hover {
                border: 2px solid white;
            }

            QPushButton:disabled {
                background-color: #475569;
            }
        """)

        central_widget = QWidget()
        self.setCentralWidget(central_widget)

        main_layout = QVBoxLayout(central_widget)

        header = QLabel(
            'AUTONOMOUS PATROL | SENSOR HEALTH MONITOR'
        )

        header.setStyleSheet("""
            font-size: 22px;
            font-weight: bold;
            color: #22D3EE;
            padding: 12px;
        """)

        main_layout.addWidget(header)

        content_layout = QHBoxLayout()

        self.patrol_map = PatrolMap()

        content_layout.addWidget(
            self.patrol_map, 3
        )

        # Sag kontrol paneli
        panel = QVBoxLayout()

        title = QLabel('KONTROL İSTASYONU')

        title.setStyleSheet("""
            font-size: 18px;
            font-weight: bold;
            color: #22D3EE;
        """)

        panel.addWidget(title)

        self.sensor_label = QLabel(
            'Sensör: WAITING'
        )

        self.robot_label = QLabel('Robot: Devriye')
        self.speed_label = QLabel('Hız: 0.40 m/s')
        self.target_label = QLabel('Hedef: B')
        self.lap_label = QLabel('Tamamlanan tur: 0')
        self.scan_label = QLabel('Ölçüm sayısı: 0')

        panel.addWidget(self.sensor_label)
        panel.addWidget(self.robot_label)
        panel.addWidget(self.speed_label)
        panel.addWidget(self.target_label)
        panel.addWidget(self.lap_label)
        panel.addWidget(self.scan_label)

        separator = QFrame()
        separator.setFrameShape(QFrame.HLine)

        separator.setStyleSheet(
            'color: #334155;'
        )

        panel.addWidget(separator)

        fault_title = QLabel('ARIZA SİMÜLASYONU')

        fault_title.setStyleSheet("""
            font-weight: bold;
            color: #22D3EE;
        """)

        panel.addWidget(fault_title)

        # Ariza olusturma butonlari
        self.buttons = []

        buttons = [
            ('NORMAL', 'normal', '#047857'),
            ('NOISE', 'noise', '#B45309'),
            ('SPIKE', 'spike', '#B91C1C'),
            ('FROZEN', 'frozen', '#7C3AED'),
            ('DROPOUT', 'dropout', '#475569')
        ]

        for text, mode, color in buttons:

            button = QPushButton(text)

            button.setStyleSheet(
                f'background-color: {color};'
            )

            button.clicked.connect(
                lambda checked, m=mode:
                self.change_fault_mode(m)
            )

            self.buttons.append(button)
            panel.addWidget(button)

        panel.addStretch()

        content_layout.addLayout(panel, 1)

        main_layout.addLayout(content_layout, 1)

        # Olay gunlugu
        log_title = QLabel('OLAY GÜNLÜĞÜ')

        log_title.setStyleSheet("""
            font-weight: bold;
            color: #22D3EE;
        """)

        main_layout.addWidget(log_title)

        self.event_log = QTextEdit()
        self.event_log.setReadOnly(True)
        self.event_log.setMaximumHeight(130)

        self.event_log.document().setMaximumBlockCount(
            200
        )

        main_layout.addWidget(self.event_log)

        self.add_log(
            'Kontrol istasyonu başlatıldı.'
        )

        # ROS 2 callback kontrolu
        self.ros_timer = QTimer(self)
        self.ros_timer.timeout.connect(self.process_ros)
        self.ros_timer.start(20)

        # Robot simulasyonu
        self.simulation_timer = QTimer(self)

        self.simulation_timer.timeout.connect(
            self.update_simulation
        )

        self.simulation_timer.start(50)

    def add_log(self, message):

        current_time = datetime.now().strftime(
            '%H:%M:%S'
        )

        self.event_log.append(
            f'[{current_time}] {message}'
        )

    # Butona basildiginda ROS 2 servisini cagir
    def change_fault_mode(self, mode):

        if self.pending_request is not None:
            return

        future = self.ros_node.set_fault_mode(mode)

        if future is None:

            self.add_log(
                'HATA: Sanal LiDAR bağlantısı yok.'
            )

            return

        self.pending_request = future
        self.requested_mode = mode
        self.request_time = time.monotonic()

        for button in self.buttons:
            button.setEnabled(False)

    def process_ros(self):

        if not rclpy.ok():
            self.close()
            return

        rclpy.spin_once(
            self.ros_node,
            timeout_sec=0
        )

        if self.pending_request is None:
            return

        if self.pending_request.done():

            try:

                response = self.pending_request.result()

                if response.results and all(
                    result.successful
                    for result in response.results
                ):

                    self.add_log(
                        'Arıza modu değiştirildi: '
                        + self.requested_mode.upper()
                    )

                else:

                    self.add_log(
                        'Parametre değişikliği reddedildi.'
                    )

            except Exception:

                self.add_log(
                    'Parametre servisi hatası.'
                )

        elif time.monotonic() - self.request_time > 3.0:

            self.pending_request.cancel()

            self.add_log(
                'Parametre servisi zaman aşımı.'
            )

        else:
            return

        self.pending_request = None

        for button in self.buttons:
            button.setEnabled(True)

    def update_simulation(self):

        now = time.monotonic()

        status = self.ros_node.sensor_status

        # Durum mesajlari kesildiyse
        # baglanti bekleniyor olarak goster
        if (
            self.ros_node.last_status_time is None
            or now - self.ros_node.last_status_time > 1.0
        ):

            status = 'WAITING'

        self.patrol_map.sensor_status = status

        self.sensor_label.setText(
            f'Sensör: {status}'
        )

        color = STATUS_COLORS.get(
            status, '#94A3B8'
        )

        self.sensor_label.setStyleSheet(
            f'color: {color}; font-weight: bold;'
            'font-size: 18px;'
        )

        # Sensor durumu degistiyse kaydet
        if status != self.previous_status:

            self.add_log(
                f'Sensör: {self.previous_status} -> {status}'
            )

            self.previous_status = status

        # Guncel LiDAR verilerini haritaya aktar
        if (
            self.ros_node.last_scan_time is not None
            and now - self.ros_node.last_scan_time < 0.5
        ):

            self.patrol_map.ranges = (
                self.ros_node.ranges
            )

            self.patrol_map.angle_min = (
                self.ros_node.angle_min
            )

            self.patrol_map.angle_increment = (
                self.ros_node.angle_increment
            )

        else:

            self.patrol_map.ranges = []

        self.scan_label.setText(
            f'Ölçüm sayısı: {len(self.patrol_map.ranges)}'
        )

        # Robotu hareket ettir
        self.patrol_map.move_robot()

        names = ['A', 'B', 'C', 'D']

        if self.previous_target != self.patrol_map.target_index:

            self.add_log(
                f'{names[self.previous_target]} '
                'kontrol noktasına ulaşıldı.'
            )

            self.previous_target = (
                self.patrol_map.target_index
            )

        self.robot_label.setText(
            'Robot: Devriye geziyor'
        )

        self.speed_label.setText(
            f'Hız: {self.patrol_map.speed:.2f} m/s'
        )

        self.target_label.setText(
            f'Hedef: {names[self.patrol_map.target_index]}'
        )

        self.lap_label.setText(
            f'Tamamlanan tur: {self.patrol_map.completed_laps}'
        )

        self.patrol_map.update()


def main():

    rclpy.init()

    app = QApplication(sys.argv)

    ros_node = DashboardNode()

    window = PatrolDashboard(ros_node)
    window.show()

    try:

        app.exec_()

    finally:

        ros_node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()