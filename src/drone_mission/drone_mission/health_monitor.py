import rclpy

from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)

from drone_interfaces.msg import SubsystemStatus


class HealthMonitor(Node):
    def __init__(self):
        super().__init__("health_monitor")

        # Store the latest status of every subsystem
        self.subsystem_statuses = {}

        # QoS compatible with subsystem status publishers.
        status_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        # Subscribe to all subsystem status reports.
        self.status_subscriber = self.create_subscription(
            SubsystemStatus,
            '/system/subsystem_status',
            self.status_callback,
            status_qos,
        )

        # Publisher for forwarding subsystem events to GCS backend.
        self.health_event_publisher = self.create_publisher(
            SubsystemStatus,
            '/system/health_events',
            status_qos,
        )

        self.get_logger().info('Health monitor started. Waiting for subsystem reports.')

    def status_callback(self, msg: SubsystemStatus):
        state_names = {
            SubsystemStatus.NOT_STARTED: 'NOT_STARTED',
            SubsystemStatus.STARTING: 'STARTING',
            SubsystemStatus.INITIALIZED: 'INITIALIZED',
            SubsystemStatus.FAILED: 'FAILED',
        }

        state_name = state_names.get(msg.state, f'UNKNOWN({msg.state})')

        previous = self.subsystem_statuses.get(msg.subsystem)

        # Update the latest subsystem status.
        self.subsystem_statuses[msg.subsystem] = {
            'state': msg.state,
            'state_name': state_name,
            'message': msg.message,
            'stamp': msg.header.stamp,
        }

        # Log only new reports or meaningful changes.
        if (previous is not None and previous['state'] == msg.state and previous['message'] == msg.message):
            return

        # Forward the subsystem event to the GCS backend.
        self.health_event_publisher.publish(msg)

        log_message = (
            f'Subsystem: {msg.subsystem} | '
            f'State: {state_name} | '
            f'Message: {msg.message}'
        )

        if msg.state == SubsystemStatus.FAILED:
            self.get_logger().error(log_message)

        elif msg.state == SubsystemStatus.INITIALIZED:
            self.get_logger().info(log_message)

        else:
            self.get_logger().info(log_message)


def main(args=None):
    rclpy.init(args=args)

    node = HealthMonitor()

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
