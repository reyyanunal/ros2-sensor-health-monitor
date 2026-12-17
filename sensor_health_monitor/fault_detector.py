import math
import statistics
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class FaultDetector(Node):

    def __init__(self):
        super().__init__('fault_detector')

        self.subscription = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10
        )

        self.status_publisher = self.create_publisher(
            String, '/sensor_status', 10
        )

        self.noise_threshold = 0.15
        self.frozen_threshold = 5
        self.timeout = 0.5

        self.previous_ranges = []
        self.frozen_count = 0
        self.last_scan_time = time.monotonic()

        self.current_status = 'WAITING'

        self.timer = self.create_timer(
            0.1, self.check_timeout
        )

        self.get_logger().info(
            'Sensor ariza tespit node baslatildi.'
        )

    def scan_callback(self, msg):

        self.last_scan_time = time.monotonic()

        ranges = list(msg.ranges)

        if not ranges:
            self.set_status('INVALID_DATA')
            return

        invalid_count = 0

        for distance in ranges:
            if (
                not math.isfinite(distance)
                or distance < msg.range_min
                or distance > msg.range_max
            ):
                invalid_count += 1

        if ranges == self.previous_ranges:
            self.frozen_count += 1
        else:
            self.frozen_count = 1

        self.previous_ranges = ranges.copy()

        if invalid_count > 0:
            self.set_status('SPIKE')
            return

        if self.frozen_count >= self.frozen_threshold:
            self.set_status('FROZEN')
            return

        noise = statistics.pstdev(ranges)

        if noise > self.noise_threshold:
            self.set_status('NOISE')
            return

        self.set_status('NORMAL')

    def check_timeout(self):

        elapsed = time.monotonic() - self.last_scan_time

        if elapsed > self.timeout:
            self.previous_ranges = []
            self.frozen_count = 0

            self.set_status('DROPOUT')

        msg = String()
        msg.data = self.current_status

        self.status_publisher.publish(msg)

    def set_status(self, new_status):

        if new_status != self.current_status:

            self.get_logger().info(
                f'Sensor durumu: '
                f'{self.current_status} -> {new_status}'
            )

            self.current_status = new_status


def main(args=None):
    rclpy.init(args=args)

    node = FaultDetector()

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