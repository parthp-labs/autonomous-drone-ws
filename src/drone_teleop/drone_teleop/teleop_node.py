import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped

from .keyboard_input import KeyboardReader


class TeleopNode(Node):

    def __init__(self):
        super().__init__('teleop_node')

        # Configurable velocity parameters
        self.declare_parameter('forward_speed', 0.5)
        self.declare_parameter('lateral_speed', 0.5)
        self.declare_parameter('vertical_speed', 0.3)
        self.declare_parameter('yaw_rate', 0.3)

        # Initial SITL safety limits
        self.max_linear_speed = 1.0
        self.max_yaw_rate = 1.0

        # Publisher
        self.publisher = self.create_publisher(
            TwistStamped, '/navigation/cmd_vel', 10)

        # Keyboard reader
        self.keyboard = KeyboardReader()

        self.active_key = None
        self.last_input_time = None
        self.input_timeout = 0.5

        self.valid_keys = {'w', 's', 'a', 'd', 'r', 'f', 'q', 'e'}

        self.timer = self.create_timer(0.1, self.timer_callback)

        self.get_logger().info('Teleoperation node started.')

    def timer_callback(self):
        # Read all available keyboard input
        key = self.keyboard.read_key()

        while key is not None:
            if key == ' ':
                self.active_key = None
                self.last_input_time = None
            elif key in self.valid_keys:
                self.active_key = key
                self.last_input_time = time.monotonic()

            key = self.keyboard.read_key()

        # Stop when keyboard input becomes stale
        if (self.last_input_time is not None and time.monotonic() - self.last_input_time > self.input_timeout):
            self.active_key = None

        # Read configurable speeds
        forward = min(max(float(self.get_parameter(
            'forward_speed').value), 0.0), self.max_linear_speed)

        lateral = min(max(float(self.get_parameter(
            'lateral_speed').value), 0.0), self.max_linear_speed)

        vertical = min(max(float(self.get_parameter(
            'vertical_speed').value), 0.0), self.max_linear_speed)

        yaw = min(max(float(self.get_parameter('yaw_rate').value),
                  0.0), self.max_yaw_rate)

        # Map keyboard input to velocity commands
        commands = {
            'w': (forward, 0.0, 0.0, 0.0),
            's': (-forward, 0.0, 0.0, 0.0),
            'a': (0.0, lateral, 0.0, 0.0),
            'd': (0.0, -lateral, 0.0, 0.0),
            'r': (0.0, 0.0, vertical, 0.0),
            'f': (0.0, 0.0, -vertical, 0.0),
            'q': (0.0, 0.0, 0.0, yaw),
            'e': (0.0, 0.0, 0.0, -yaw),
        }

        vx, vy, vz, yaw_rate = commands.get(self.active_key,
                                            (0.0, 0.0, 0.0, 0.0))

        msg = TwistStamped()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'

        msg.twist.linear.x = float(vx)
        msg.twist.linear.y = float(vy)
        msg.twist.linear.z = float(vz)
        msg.twist.angular.x = 0.0
        msg.twist.angular.y = 0.0
        msg.twist.angular.z = float(yaw_rate)

        self.publisher.publish(msg)

    def publish_stop(self):
        """Publish a zero-velocity command."""

        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'

        self.publisher.publish(msg)

    def shutdown(self):
        self.publish_stop()
        self.keyboard.restore()


def main(args=None):

    rclpy.init(args=args)
    node = None

    try:
        node = TeleopNode()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
