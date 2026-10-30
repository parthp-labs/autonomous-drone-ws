import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)
import math


class MavlinkBridge(Node):
    def __init__(self):
        super().__init__('mavlink_bridge')

        self.get_logger().info('MAVLink bridge node initialized')

        cmd_vel_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.cmd_vel_subscriber = self.create_subscription(
            TwistStamped,
            '/navigation/cmd_vel',
            self.cmd_vel_callback,
            cmd_vel_qos,
        )

    def cmd_vel_callback(self, msg: TwistStamped):
        if msg.header.frame_id != 'base_link':
            self.get_logger().warning(
                f'Rejected command: expected base_link, '
                f'received {msg.header.frame_id}'
            )
            return

        # Validating velocity values
        command_values = (
            msg.twist.linear.x,
            msg.twist.linear.y,
            msg.twist.linear.z,
            msg.twist.angular.x,
            msg.twist.angular.y,
            msg.twist.angular.z,
        )

        if not all(math.isfinite(value) for value in command_values):
            self.get_logger().warning(
                'Rejected command: non-finite velocity component'
            )
            return

        self.get_logger().info(
            f'Command received | '
            f'Frame: {msg.header.frame_id} | '
            f'Linear: ({msg.twist.linear.x:.2f}, '
            f'{msg.twist.linear.y:.2f}, '
            f'{msg.twist.linear.z:.2f}) | '
            f'Angular: ({msg.twist.angular.x:.2f}, '
            f'{msg.twist.angular.y:.2f}, '
            f'{msg.twist.angular.z:.2f})'
        )


def main(args=None):
    rclpy.init(args=args)

    node = MavlinkBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
