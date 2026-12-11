import time
import math

import rclpy
from rclpy.clock import Clock
from rclpy.clock_type import ClockType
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
        self.initialized_subsystems = set()

        # Heartbeat monitoring configuration
        self.last_heartbeat = {}
        self.heartbeat_timeout_sec = 3.0
        self.offline_reported = set()

        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)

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
        
        # Subscribe to all subsystem heartbeat
        heartbeat_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.heartbeat_subscriber = self.create_subscription(
            SubsystemStatus,
            '/system/subsystem_heartbeat',
            self.heartbeat_callback,
            heartbeat_qos,
        )
        self.health_check_timer = self.create_timer(0.5, self.check_heartbeat_health,clock=self.steady_clock,)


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
            SubsystemStatus.WORKING: 'WORKING',
            SubsystemStatus.OFFLINE: 'OFFLINE',
        }

        state_name = state_names.get(msg.state, f'UNKNOWN({msg.state})')

        previous = self.subsystem_statuses.get(msg.subsystem)
        
        # Record local heartbeat reception time.
        received_at = self.steady_clock.now().nanoseconds / 1e9

        # Determine whether heartbeat monitoring should be active.
        heartbeat_expected = ((previous is not None and previous['heartbeat_expected']) or msg.state in (SubsystemStatus.INITIALIZED,SubsystemStatus.WORKING))

        # Check whether this subsystem was previously marked offline.
        was_offline = (previous is not None and previous['offline_reported'])

        # Update the latest subsystem status.
        self.subsystem_statuses[msg.subsystem] = {
            'state': msg.state,
            'state_name': state_name,
            'message': msg.message,
            'stamp': msg.header.stamp,
            
            # Heartbeat tracking
            'last_heartbeat_time': received_at,
            'heartbeat_expected': heartbeat_expected,
            'offline_reported': False,
        }
        
        if msg.state == SubsystemStatus.STARTING:
            self.initialized_subsystems.discard(msg.subsystem)
            self.last_heartbeat.pop(msg.subsystem, None)
            self.offline_reported.discard(msg.subsystem)
        elif msg.state in (SubsystemStatus.INITIALIZED, SubsystemStatus.WORKING):
            self.initialized_subsystems.add(msg.subsystem)

            if was_offline:
                self.offline_reported.discard(msg.subsystem)
       
        # Log only new reports or meaningful changes.
        if (previous is not None and previous['state'] == msg.state and previous['message'] == msg.message and not was_offline):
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

    def heartbeat_callback(self, msg: SubsystemStatus):
        self.last_heartbeat[msg.subsystem] = self.steady_clock.now()

        # A heartbeat has returned after an OFFLINE event.
        if msg.subsystem not in self.offline_reported:
            return

        # A heartbeat alone does not mean the subsystem is healthy.
        if msg.state not in (
            SubsystemStatus.INITIALIZED,
            SubsystemStatus.WORKING,
        ):
            return

        self.offline_reported.remove(msg.subsystem)

        state_name = {SubsystemStatus.INITIALIZED: 'INITIALIZED',SubsystemStatus.WORKING: 'WORKING'}[msg.state]

        # Update the Health Monitor's internal status.
        status = self.subsystem_statuses.get(msg.subsystem)

        if status is not None:
            status.update({'state': int(msg.state),'state_name': state_name,'message': msg.message,'offline_reported': False})

        # Publish recovery event.
        recovery_msg = SubsystemStatus()
        recovery_msg.header.stamp = self.get_clock().now().to_msg()
        recovery_msg.subsystem = msg.subsystem
        recovery_msg.state = msg.state
        recovery_msg.message = (
            f"Heartbeat restored. Subsystem reports {state_name}: "
            f"{msg.message}"
        )

        self.health_event_publisher.publish(recovery_msg)

        self.get_logger().info(f"{msg.subsystem} heartbeat restored. "f"Current state: {state_name}")
            
    def check_heartbeat_health(self):
        now = self.steady_clock.now()

        for subsystem, last_seen in self.last_heartbeat.items():
            elapsed_sec = (now - last_seen).nanoseconds / 1e9

            # Ignore uninitialized subsystems
            if subsystem not in self.initialized_subsystems:
                continue
            
            if elapsed_sec > self.heartbeat_timeout_sec:
                # Avoid publishing OFFLINE repeatedly.
                if subsystem in self.offline_reported:
                    continue

                self.offline_reported.add(subsystem)
                
                status = self.subsystem_statuses.get(subsystem)

                if status is not None:
                    status.update({
                        'state': int(SubsystemStatus.OFFLINE),
                        'state_name': 'OFFLINE',
                        'message': (
                            f"Heartbeat timeout: no heartbeat received "
                            f"for {elapsed_sec:.1f} seconds"
                        ),
                        'offline_reported': True,
                    })

                offline_msg = SubsystemStatus()
                offline_msg.header.stamp = (self.get_clock().now().to_msg())
                offline_msg.subsystem = subsystem
                offline_msg.state = SubsystemStatus.OFFLINE
                offline_msg.message = (
                    f"Heartbeat timeout: no heartbeat received "
                    f"for {elapsed_sec:.1f} seconds"
                )

                self.health_event_publisher.publish(offline_msg)

                self.get_logger().error(
                    f"{subsystem} is OFFLINE. "
                    f"No heartbeat for {elapsed_sec:.1f} seconds."
                )
        
    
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
