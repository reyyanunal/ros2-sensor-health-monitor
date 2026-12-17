import sys
import math

from PyQt5.QtWidgets import (
    QApplication, QWidget, QMainWindow,
    QHBoxLayout, QVBoxLayout, QLabel
)

from PyQt5.QtGui import QPainter, QColor, QPen, QFont
from PyQt5.QtCore import Qt, QTimer


class PatrolMap(QWidget):

    def __init__(self):
        super().__init__()

        self.setMinimumSize(650, 500)

        # Devriye kontrol noktalari
        self.waypoints = [
            (100, 100),
            (550, 100),
            (550, 400),
            (100, 400)
        ]

        # Robotun baslangic konumu
        self.robot_x = 100
        self.robot_y = 100
        self.robot_angle = 0.0

        # Gorev bilgileri
        self.target_index = 1
        self.completed_laps = 0

        # Hareket parametreleri
        self.speed = 0.40
        self.pixels_per_meter = 100

    def paintEvent(self, event):

        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        painter.scale(
            self.width() / 650,
            self.height() / 500
        )

        painter.fillRect(
            0, 0, 650, 500, QColor('#101827')
        )

        self.draw_grid(painter)
        self.draw_route(painter)
        self.draw_building(painter)
        self.draw_waypoints(painter)
        self.draw_robot(painter)

    # Haritanin izgara yapisi
    def draw_grid(self, painter):

        painter.setPen(QPen(QColor('#243247'), 1))

        for x in range(0, 650, 25):
            painter.drawLine(x, 0, x, 500)

        for y in range(0, 500, 25):
            painter.drawLine(0, y, 650, y)

    # Devriye rotasi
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

    # Endustriyel tesis
    def draw_building(self, painter):

        painter.setPen(QPen(QColor('#64748B'), 2))
        painter.setBrush(QColor('#334155'))

        painter.drawRoundedRect(
            220, 170, 210, 160, 10, 10
        )

        painter.setPen(QColor('#CBD5E1'))
        painter.setFont(QFont('Arial', 12))

        painter.drawText(260, 245, 'ENDÜSTRİYEL')
        painter.drawText(300, 270, 'TESİS')

    # Kontrol noktalari
    def draw_waypoints(self, painter):

        names = ['A', 'B', 'C', 'D']

        for i, (x, y) in enumerate(self.waypoints):

            # Aktif hedefi farkli renkte goster
            if i == self.target_index:
                painter.setPen(QPen(QColor('#FBBF24'), 2))
                painter.setBrush(QColor('#854D0E'))
            else:
                painter.setPen(QPen(QColor('#38BDF8'), 2))
                painter.setBrush(QColor('#164E63'))

            painter.drawEllipse(x - 14, y - 14, 28, 28)

            painter.setPen(QColor('#FFFFFF'))
            painter.setFont(QFont('Arial', 11))

            painter.drawText(x - 5, y + 5, names[i])

    # Robotun govdesi ve hareket yonu
    def draw_robot(self, painter):

        x = int(self.robot_x)
        y = int(self.robot_y)

        painter.setPen(QPen(QColor('#FFFFFF'), 2))
        painter.setBrush(QColor('#14B8A6'))

        painter.drawEllipse(x - 20, y - 20, 40, 40)

        painter.setPen(QPen(QColor('#FFFFFF'), 3))

        end_x = x + 17 * math.cos(self.robot_angle)
        end_y = y + 17 * math.sin(self.robot_angle)

        painter.drawLine(
            x, y, int(end_x), int(end_y)
        )

        painter.setBrush(QColor('#FFFFFF'))
        painter.drawEllipse(x - 4, y - 4, 8, 8)

    # Otonom devriye algoritmasi
    def move_robot(self):

        if self.speed <= 0:
            return

        target_x, target_y = self.waypoints[self.target_index]

        dx = target_x - self.robot_x
        dy = target_y - self.robot_y

        distance = math.hypot(dx, dy)

        # Her 50 milisaniyedeki hareket miktari
        step = self.speed * self.pixels_per_meter * 0.05

        # Robotun hareket yonunu hesapla
        if distance > 0:
            self.robot_angle = math.atan2(dy, dx)

        # Hedef noktasina ulasildi
        if distance <= step:

            self.robot_x = target_x
            self.robot_y = target_y

            # A noktasina donuldugunde tur tamamlanir
            if self.target_index == 0:
                self.completed_laps += 1

            # Siradaki kontrol noktasini sec
            self.target_index = (
                self.target_index + 1
            ) % len(self.waypoints)

        else:

            self.robot_x += step * dx / distance
            self.robot_y += step * dy / distance

        self.update()


class PatrolDashboard(QMainWindow):

    def __init__(self):
        super().__init__()

        self.setWindowTitle('ROS 2 - Autonomous Patrol Robot')
        self.resize(1000, 600)

        self.setStyleSheet("""
            QWidget {
                background-color: #0F172A;
                color: #E2E8F0;
                font-size: 15px;
            }

            QLabel {
                padding: 8px;
            }
        """)

        central_widget = QWidget()
        self.setCentralWidget(central_widget)

        main_layout = QHBoxLayout(central_widget)

        # Sol taraftaki harita
        self.patrol_map = PatrolMap()
        main_layout.addWidget(self.patrol_map, 3)

        # Sag taraftaki kontrol paneli
        panel = QVBoxLayout()

        title = QLabel('KONTROL İSTASYONU')

        title.setStyleSheet("""
            font-size: 20px;
            font-weight: bold;
            color: #22D3EE;
        """)

        panel.addWidget(title)

        self.sensor_label = QLabel(
            'Sensör: Bağlantı bekleniyor'
        )

        self.robot_label = QLabel('Robot: Bekliyor')
        self.speed_label = QLabel('Hız: 0.00 m/s')
        self.target_label = QLabel('Hedef: B')
        self.lap_label = QLabel('Tamamlanan tur: 0')

        panel.addWidget(self.sensor_label)
        panel.addWidget(self.robot_label)
        panel.addWidget(self.speed_label)
        panel.addWidget(self.target_label)
        panel.addWidget(self.lap_label)

        panel.addStretch()

        main_layout.addLayout(panel, 1)

        # Simulasyon zamanlayicisi
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_simulation)
        self.timer.start(50)

    # Robotu ve kontrol panelini guncelle
    def update_simulation(self):

        self.patrol_map.move_robot()

        names = ['A', 'B', 'C', 'D']

        if self.patrol_map.speed > 0:
            self.robot_label.setText('Robot: Devriye geziyor')
            self.robot_label.setStyleSheet('color: #34D399;')
        else:
            self.robot_label.setText('Robot: Durdu')
            self.robot_label.setStyleSheet('color: #F87171;')

        self.speed_label.setText(
            f'Hız: {self.patrol_map.speed:.2f} m/s'
        )

        self.target_label.setText(
            f'Hedef: {names[self.patrol_map.target_index]}'
        )

        self.lap_label.setText(
            f'Tamamlanan tur: {self.patrol_map.completed_laps}'
        )


def main():

    app = QApplication(sys.argv)

    window = PatrolDashboard()
    window.show()

    sys.exit(app.exec_())


if __name__ == '__main__':
    main()