import math
import statistics
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan
from std_msgs.msg import String, Float32


class GazeboFaultDetector(Node):

    def __init__(self):
        super().__init__('gazebo_fault_detector')

        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.status_publisher = self.create_publisher(
            String, '/sensor_status', 10
        )

        self.noise_publisher = self.create_publisher(
            Float32, '/sensor_noise', 10
        )

        self.declare_parameter('noise_threshold', 0.12)

        self.min_neighbors = 20
        self.frozen_threshold = 5
        self.timeout = 0.5

        self.previous_stamp = None
        self.frozen_count = 0

        self.last_scan_time = time.monotonic()

        self.current_status = 'WAITING'
        self.noise_score = float('nan')

        self.timer = self.create_timer(
            0.1, self.check_timeout
        )

        self.get_logger().info(
            'Gazebo sensor ariza tespit node baslatildi.'
        )

    def scan_callback(self, msg):

        self.last_scan_time = time.monotonic()
        self.noise_score = float('nan')

        ranges = list(msg.ranges)

        if not ranges:
            self.set_status('INVALID_DATA')
            return

        # Zaman damgasi kontrolu
        stamp = (
            msg.header.stamp.sec,
            msg.header.stamp.nanosec
        )

        if stamp == self.previous_stamp:

            self.frozen_count += 1

        else:

            self.frozen_count = 1

        self.previous_stamp = stamp

        # Gecersiz olcum kontrolu
        for distance in ranges:

            # Pozitif sonsuz: menzil icinde nesne yok
            if distance == float('inf'):
                continue

            # Diger sayisal gecersizlikler
            if not math.isfinite(distance):

                self.set_status('INVALID_DATA')
                return

            # Sensor sinirlari disindaki olcumler
            if (
                distance < msg.range_min
                or distance > msg.range_max
            ):

                self.set_status('SPIKE')
                return

        # Donmus tarama kontrolu
        if self.frozen_count >= self.frozen_threshold:

            self.set_status('FROZEN')
            return

        # YEREL SAPMA ANALIZI
        differences = []

        for i in range(1, len(ranges) - 1):

            left = ranges[i - 1]
            center = ranges[i]
            right = ranges[i + 1]

            if all(
                math.isfinite(value)
                for value in (left, center, right)
            ):

                neighbor_average = (left + right) / 2

                difference = abs(
                    center - neighbor_average
                )

                differences.append(difference)

        # Analiz icin yeterli veri yoksa
        if len(differences) < self.min_neighbors:

            self.set_status('INSUFFICIENT_DATA')
            return

        # Yerel sapmalarin medyanini hesapla
        self.noise_score = statistics.median(
            differences
        )

        threshold = self.get_parameter(
            'noise_threshold'
        ).value

        if self.noise_score > threshold:

            self.set_status('NOISE')

        else:

            self.set_status('NORMAL')

    def check_timeout(self):

        elapsed = (
            time.monotonic() - self.last_scan_time
        )

        if elapsed > self.timeout:

            self.previous_stamp = None
            self.frozen_count = 0
            self.noise_score = float('nan')

            self.set_status('DROPOUT')

        # Sensor durumunu yayinla
        status_msg = String()
        status_msg.data = self.current_status

        self.status_publisher.publish(status_msg)

        # Hesaplanan gurultu skorunu yayinla
        noise_msg = Float32()
        noise_msg.data = float(self.noise_score)

        self.noise_publisher.publish(noise_msg)

    def set_status(self, new_status):

        if new_status != self.current_status:

            self.get_logger().info(
                f'Sensor: {self.current_status} -> {new_status}'
                f' | Yerel sapma: {self.noise_score:.4f} m'
            )

            self.current_status = new_status


def main(args=None):

    rclpy.init(args=args)

    node = GazeboFaultDetector()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()