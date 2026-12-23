import math
import time

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import String


class GazeboPatrolController(Node):

    def __init__(self):
        super().__init__('gazebo_patrol_controller')

        # Robotun anlik konumu
        self.x = None
        self.y = None
        self.yaw = 0.0

        # Guvenlik kontrolcusu
        self.speed_limit = 0.0
        self.last_safety_time = None

        # Devriye bilgileri
        self.waypoints = []
        self.target_index = 0
        self.completed_laps = 0

        # Kontrol parametreleri
        self.kp_linear = 0.7
        self.kp_angular = 1.5
        self.max_angular_speed = 0.8
        self.goal_tolerance = 0.12
        self.safety_timeout = 0.5

        # ROS 2 subscriber
        self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        self.create_subscription(
            Twist,
            '/patrol_speed_limit',
            self.safety_callback,
            10
        )

        # ROS 2 publisher
        self.velocity_publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        self.status_publisher = self.create_publisher(
            String,
            '/patrol_status',
            10
        )

        # 20 Hz kontrol dongusu
        self.timer = self.create_timer(
            0.05,
            self.control_loop
        )

        self.get_logger().info(
            'Gazebo otonom devriye kontrolcusu baslatildi.'
        )

    def odom_callback(self, msg):

        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation

        self.x = position.x
        self.y = position.y

        # Quaternion -> Yaw
        siny_cosp = 2.0 * (
            orientation.w * orientation.z
            + orientation.x * orientation.y
        )

        cosy_cosp = 1.0 - 2.0 * (
            orientation.y ** 2
            + orientation.z ** 2
        )

        self.yaw = math.atan2(
            siny_cosp,
            cosy_cosp
        )

        # Ilk odometri geldiginde rota olustur
        if not self.waypoints:

            start_x = self.x
            start_y = self.y

            # Baslangic konumuna gore kucuk test rotasi
            self.waypoints = [
                (start_x + 0.7, start_y),
                (start_x + 0.7, start_y + 0.7),
                (start_x, start_y + 0.7),
                (start_x, start_y)
            ]

            self.get_logger().info(
                'Devriye rotasi olusturuldu.'
            )

    def safety_callback(self, msg):

        self.speed_limit = max(
            0.0,
            msg.linear.x
        )

        self.last_safety_time = time.monotonic()

    def normalize_angle(self, angle):

        return math.atan2(
            math.sin(angle),
            math.cos(angle)
        )

    def publish_velocity(self, linear, angular):

        msg = Twist()

        msg.linear.x = float(linear)
        msg.angular.z = float(angular)

        self.velocity_publisher.publish(msg)

    def publish_status(self, status):

        msg = String()
        msg.data = status

        self.status_publisher.publish(msg)

    def control_loop(self):

        # Odometri gelmediyse hareket etme
        if self.x is None or not self.waypoints:

            self.publish_velocity(0.0, 0.0)
            self.publish_status('WAITING_ODOM')
            return

        # Guvenlik baglantisi kontrolu
        if (
            self.last_safety_time is None
            or time.monotonic() - self.last_safety_time
            > self.safety_timeout
        ):

            self.publish_velocity(0.0, 0.0)
            self.publish_status('SAFETY_TIMEOUT')
            return

        # Ariza durumunda dur
        if self.speed_limit <= 0.0:

            self.publish_velocity(0.0, 0.0)
            self.publish_status('STOPPED')
            return

        # Aktif hedef
        target_x, target_y = self.waypoints[
            self.target_index
        ]

        dx = target_x - self.x
        dy = target_y - self.y

        distance = math.hypot(dx, dy)

        # Hedefe ulasildi
        if distance < self.goal_tolerance:

            self.get_logger().info(
                f'Hedef {self.target_index + 1} tamamlandi.'
            )

            self.target_index = (
                self.target_index + 1
            ) % len(self.waypoints)

            if self.target_index == 0:

                self.completed_laps += 1

                self.get_logger().info(
                    f'Tamamlanan tur: {self.completed_laps}'
                )

            self.publish_velocity(0.0, 0.0)
            self.publish_status('WAYPOINT_REACHED')
            return

        # Hedef acisi
        target_angle = math.atan2(dy, dx)

        # Robotun yon hatasi
        angle_error = self.normalize_angle(
            target_angle - self.yaw
        )

        # P kontrolcu: acisal hiz
        angular_speed = self.kp_angular * angle_error

        angular_speed = max(
            -self.max_angular_speed,
            min(self.max_angular_speed, angular_speed)
        )

        # Robot hedefe bakmiyorsa once don
        if abs(angle_error) > 0.25:

            linear_speed = 0.0

        else:

            # P kontrolcu: dogrusal hiz
            linear_speed = min(
                self.speed_limit,
                self.kp_linear * distance
            )

        self.publish_velocity(
            linear_speed,
            angular_speed
        )

        self.publish_status('PATROLLING')

    def stop_robot(self):

        for _ in range(5):
            self.publish_velocity(0.0, 0.0)


def main(args=None):

    rclpy.init(args=args)

    node = GazeboPatrolController()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        node.stop_robot()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()