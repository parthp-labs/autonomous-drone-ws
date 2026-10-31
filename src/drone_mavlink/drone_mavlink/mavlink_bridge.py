import rclpy
from rclpy.node import Node

from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)
from rclpy.clock import Clock
from rclpy.clock_type import ClockType

import math

from geometry_msgs.msg import TwistStamped, Vector3Stamped
from std_msgs.msg import String
from drone_interfaces.msg import DroneState

from .mavlink_backend import MavlinkBackend


class MavlinkBridge(Node):
    def __init__(self):
        super().__init__('mavlink_bridge')

        # MAVLink connection configuration
        self.declare_parameter("connection_string", "udpin:127.0.0.1:14551")
        connection_string = self.get_parameter('connection_string').value

        # MAVLink telemetry backend
        self.mavlink_backend = MavlinkBackend(connection_string)

        self.get_logger().info(f'Connecting to ArduPilot: {connection_string}')

        if not self.mavlink_backend.connect(timeout=10):
            raise RuntimeError("Failed to receive ArduPilot heartbeat")

        self.get_logger().info(
            f"Connected to ArduPilot | Mode: " f"{self.mavlink_backend.flight_mode}")

        # Monotonic clock for watchdog timer
        self.declare_parameter('command_timeout_sec', 0.5)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.command_timeout_sec = float(
            self.get_parameter('command_timeout_sec').value)

        self.last_valid_command_time = None
        self.watchdog_expired = False

        self.get_logger().info('MAVLink bridge node initialized')

        # Subscribers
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

        # Publishers
        self.attitude_publisher = self.create_publisher(
            Vector3Stamped,
            '/drone/attitude',
            10,
        )

        self.flight_mode_publisher = self.create_publisher(
            String,
            '/drone/flight_mode',
            10,
        )

        self.drone_state_publisher = self.create_publisher(
            DroneState,
            '/drone/state',
            10,
        )

        # Timers
        self.watchdog_timer = self.create_timer(
            0.05,
            self.watchdog_callback,
            clock=self.steady_clock,
        )

        self.telemetry_timer = self.create_timer(
            0.1,
            self.publish_telemetry,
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

        self.last_valid_command_time = self.steady_clock.now()
        self.watchdog_expired = False

        self.get_logger().warning(
            'Navigation command received but forwarding is disabled. ''Command discarded.')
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

    def watchdog_callback(self):
        if self.last_valid_command_time is None:
            return

        if self.watchdog_expired:
            return

        elapsed = (self.steady_clock.now() - self.last_valid_command_time)

        if elapsed.nanoseconds > self.command_timeout_sec * 1e9:
            self.watchdog_expired = True

            self.get_logger().info(
                'Navigation command stream timed out. ''No command was sent to ArduPilot.')
            self.get_logger().warning(
                f'Command watchdog expired after 'f'{elapsed.nanoseconds / 1e9:.3f} seconds')

    def publish_telemetry(self):
        # Read available MAVLink messages
        self.mavlink_backend.read_telemetry()

        # Attitude publisher
        roll, pitch, yaw = self.mavlink_backend.attitude_rpy

        attitude_msg = Vector3Stamped()
        attitude_msg.header.stamp = self.get_clock().now().to_msg()
        attitude_msg.header.frame_id = 'base_link'

        attitude_msg.vector.x = roll  # Roll (rad)
        attitude_msg.vector.y = pitch  # Pitch (rad)
        attitude_msg.vector.z = yaw  # Yaw (rad)

        self.attitude_publisher.publish(attitude_msg)

        # Flight mode publisher
        flight_mode_msg = String()
        flight_mode_msg.data = self.mavlink_backend.flight_mode
        self.flight_mode_publisher.publish(flight_mode_msg)

        # Complete drone state publisher
        state_msg = DroneState()

        state_msg.header.stamp = self.get_clock().now().to_msg()
        state_msg.header.frame_id = 'base_link'

        state_msg.flight_mode = self.mavlink_backend.flight_mode
        state_msg.armed = self.mavlink_backend.armed
        state_msg.connected = self.mavlink_backend.connected

        # Convert backend Euler angles (radians) to quaternion
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)

        state_msg.orientation.x = sr * cp * cy - cr * sp * sy
        state_msg.orientation.y = cr * sp * cy + sr * cp * sy
        state_msg.orientation.z = cr * cp * sy - sr * sp * cy
        state_msg.orientation.w = cr * cp * cy + sr * sp * sy

        # Battery percentage received from MAVLink
        state_msg.battery_remaining_pct = self.mavlink_backend.battery_remaining_pct

        self.drone_state_publisher.publish(state_msg)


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
