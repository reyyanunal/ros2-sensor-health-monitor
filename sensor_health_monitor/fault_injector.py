import math
import random
from copy import deepcopy

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan
from rcl_interfaces.msg import SetParametersResult


class FaultInjector(Node):

    def __init__(self):
        super().__init__('fault_injector')

        self.valid_modes = (
            'normal', 'noise', 'spike', 'frozen', 'dropout'
        )

        self.declare_parameter('fault_mode', 'normal')

        self.add_on_set_parameters_callback(
            self.validate_parameters
        )

        self.subscription = self.create_subscription(
            LaserScan,
            '/scan_raw',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.publisher_ = self.create_publisher(
            LaserScan, '/scan', 10
        )

        self.previous_mode = 'normal'
        self.frozen_scan = None

        self.noise_amplitude = 0.60
        self.spike_count = 10

        self.get_logger().info(
            'Gazebo LiDAR ariza enjeksiyon node baslatildi.'
        )

    # Gecersiz parametre girislerini engelle
    def validate_parameters(self, parameters):

        for parameter in parameters:

            if parameter.name == 'fault_mode':

                if parameter.value not in self.valid_modes:

                    return SetParametersResult(
                        successful=False,
                        reason='Gecersiz ariza modu.'
                    )

        return SetParametersResult(successful=True)

    # Gazebo'dan gelen her LiDAR taramasini isle
    def scan_callback(self, msg):

        mode = self.get_parameter('fault_mode').value

        if mode != self.previous_mode:

            self.get_logger().info(
                f'Sensor modu: {self.previous_mode} -> {mode}'
            )

            self.frozen_scan = None
            self.previous_mode = mode

        # Veri kesilmesi
        if mode == 'dropout':
            return

        # Orijinal sensor mesajini koru
        scan = deepcopy(msg)

        # Yuksek olcum gurultusu
        if mode == 'noise':

            ranges = list(scan.ranges)

            for i, distance in enumerate(ranges):

                if (
                    math.isfinite(distance)
                    and scan.range_min <= distance <= scan.range_max
                ):

                    noisy_distance = distance + random.uniform(
                        -self.noise_amplitude,
                        self.noise_amplitude
                    )

                    ranges[i] = max(
                        scan.range_min,
                        min(scan.range_max, noisy_distance)
                    )

            scan.ranges = ranges

        # Olcum sinirlari disinda ani degerler
        elif mode == 'spike':

            ranges = list(scan.ranges)

            count = min(
                self.spike_count, len(ranges)
            )

            indices = random.sample(
                range(len(ranges)), count
            )

            for index in indices:

                ranges[index] = scan.range_max + 2.0

            scan.ranges = ranges

        # Sensor taramasinin donmasi
        elif mode == 'frozen':

            if self.frozen_scan is None:

                self.frozen_scan = deepcopy(scan)

            scan = deepcopy(self.frozen_scan)

        # Islenmis LiDAR verisini yayinla
        self.publisher_.publish(scan)


def main(args=None):

    rclpy.init(args=args)

    node = FaultInjector()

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