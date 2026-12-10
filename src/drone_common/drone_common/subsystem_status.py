from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)

from drone_interfaces.msg import SubsystemStatus

from rclpy.clock import Clock
from rclpy.clock_type import ClockType

class SubsystemStatusPublisher:

    def __init__(self, node, subsystem_name):
        self.node = node
        self.subsystem_name = subsystem_name
        
        # Heartbeat
        self.heartbeat_interval_sec = 1.0

        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)

        # Status publisher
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
        
        # Heartbeat publisher
        heartbeat_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.heartbeat_publisher = node.create_publisher(
            SubsystemStatus,
            '/system/subsystem_heartbeat',
            heartbeat_qos,
        )
                
        self.current_state = SubsystemStatus.STARTING
        self.current_message = "Subsystem is initializing"

        self.publish(SubsystemStatus.STARTING, "Subsystem is initializing")
        
        self.heartbeat_timer = node.create_timer(self.heartbeat_interval_sec,self.heartbeat_callback,clock=self.steady_clock)
        
    def publish(self, state, message):
        status = SubsystemStatus()
        
        self.current_state = state
        self.current_message = message 
        
        status.header.stamp = self.node.get_clock().now().to_msg()
        status.subsystem = self.subsystem_name
        status.state = state
        status.message = message

        self.publisher.publish(status)

    def publish_current_status(self):
        status = SubsystemStatus()

        status.header.stamp = self.node.get_clock().now().to_msg()
        status.subsystem = self.subsystem_name
        status.state = self.current_state
        status.message = self.current_message

        self.publisher.publish(status)

    def heartbeat_callback(self):
        status = SubsystemStatus()

        status.header.stamp = self.node.get_clock().now().to_msg()
        status.subsystem = self.subsystem_name
        status.state = self.current_state
        status.message = self.current_message

        self.heartbeat_publisher.publish(status)