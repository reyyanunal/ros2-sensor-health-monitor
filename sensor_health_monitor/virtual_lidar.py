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

        self.timer = self.create_timer(
            0.1, self.publish_scan
        )

        self.get_logger().info('Sanal LiDAR baslatildi.')

    def publish_scan(self):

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

        scan.ranges = [
            2.0 + random.uniform(-0.05, 0.05)
            for _ in range(360)
        ]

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