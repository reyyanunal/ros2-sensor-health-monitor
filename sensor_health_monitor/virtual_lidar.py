import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import math
import random


class VirtualLidar(Node):

    def __init__(self):
        super().__init__('virtual_lidar')

        self.publisher_ = self.create_publisher(
            LaserScan, '/scan', 10
        )

        self.declare_parameter('fault_mode', 'normal')

        self.previous_mode = 'normal'
        self.frozen_ranges = []

        self.timer = self.create_timer(
            0.1, self.publish_scan
        )

        self.get_logger().info('Sanal LiDAR baslatildi.')

    def generate_normal_ranges(self):
        return [
            2.0 + random.uniform(-0.05, 0.05)
            for _ in range(360)
        ]

    def generate_ranges(self, mode):

        ranges = self.generate_normal_ranges()

        if mode == 'noise':
            ranges = [
                2.0 + random.uniform(-0.60, 0.60)
                for _ in range(360)
            ]

        elif mode == 'spike':
            for _ in range(10):
                index = random.randrange(360)
                ranges[index] = 8.0

        elif mode == 'frozen':
            if not self.frozen_ranges:
                self.frozen_ranges = ranges.copy()

            ranges = self.frozen_ranges.copy()

        return ranges

    def publish_scan(self):

        mode = self.get_parameter('fault_mode').value

        if mode != self.previous_mode:
            self.get_logger().info(
                f'Sensor modu: {self.previous_mode} -> {mode}'
            )

            self.frozen_ranges = []
            self.previous_mode = mode

        if mode == 'dropout':
            return

        scan = LaserScan()

        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = 'laser_frame'

        scan.angle_min = -math.pi
        scan.angle_increment = math.pi / 180
        scan.angle_max = scan.angle_min + 359 * scan.angle_increment

        scan.scan_time = 0.1
        scan.time_increment = 0.0

        scan.range_min = 0.12
        scan.range_max = 3.5

        scan.ranges = self.generate_ranges(mode)

        self.publisher_.publish(scan)


def main(args=None):
    rclpy.init(args=args)

    node = VirtualLidar()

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