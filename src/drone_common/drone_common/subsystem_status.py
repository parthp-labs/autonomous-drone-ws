from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)

from drone_interfaces.msg import SubsystemStatus


class SubsystemStatusPublisher:

    def __init__(self, node, subsystem_name):
        self.node = node
        self.subsystem_name = subsystem_name

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.publisher = node.create_publisher(
            SubsystemStatus,
            '/system/subsystem_status',
            qos,
        )

        self.publish(
            SubsystemStatus.STARTING,
            "Subsystem is initializing",
        )

    def publish(self, state, message):
        status = SubsystemStatus()

        status.header.stamp = self.node.get_clock().now().to_msg()
        status.subsystem = self.subsystem_name
        status.state = state
        status.message = message

        self.publisher.publish(status)
