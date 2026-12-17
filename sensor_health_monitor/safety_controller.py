import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist


class SafetyController(Node):
    def __init__(self):
        super().__init__('safety_controller')
        self.create_subscription(String, '/sensor_status', self.on_status, 10)
        self.velocity_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/robot_state', 10)
        self.status = 'WAITING'
        self.state = 'FAULT'
        self.last_status = None
        self.normal_since = None
        self.create_timer(0.1, self.control)

    def on_status(self, msg):
        now = time.monotonic()
        if self.last_status is None or now - self.last_status > 0.5:
            self.normal_since = None
            self.change_state('FAULT')
        self.last_status = now
        self.status = msg.data
        if self.status != 'NORMAL':
            self.normal_since = None
            if self.status != 'NOISE' or self.state not in ('NORMAL', 'WARNING'):
                self.change_state('FAULT')
            else:
                self.change_state('WARNING')
        elif self.normal_since is None:
            self.normal_since = now

    def change_state(self, state):
        if state != self.state:
            self.get_logger().info(f'{self.state} -> {state} | Sensor: {self.status}')
            self.state = state

    def control(self):
        now = time.monotonic()
        if self.last_status is None or now - self.last_status > 0.5:
            self.normal_since = None
            self.change_state('FAULT')
        elif self.status == 'NORMAL':
            if self.normal_since is None:
                self.normal_since = now
            self.change_state('NORMAL' if now - self.normal_since >= 2.0 else 'RECOVERY')
        elif self.status == 'NOISE' and self.state in ('NORMAL', 'WARNING'):
            self.change_state('WARNING')
        else:
            self.change_state('FAULT')
        cmd = Twist()
        cmd.linear.x = {'NORMAL': 0.40, 'WARNING': 0.15}.get(self.state, 0.0)
        self.velocity_pub.publish(cmd)
        self.state_pub.publish(String(data=self.state))


def main(args=None):
    rclpy.init(args=args)
    node = SafetyController()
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