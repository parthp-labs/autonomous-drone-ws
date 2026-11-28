import math

import rclpy
from rclpy.node import Node

from drone_gcs.udp_transport import UdpTelemetrySender
from drone_common.subsystem_status import SubsystemStatusPublisher
from drone_interfaces.msg import DroneState, SubsystemStatus, MissionState

from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)


def quaternion_to_euler(q):
    """Convert quaternion to roll, pitch and yaw in radians."""

    x = float(q.x)
    y = float(q.y)
    z = float(q.z)
    w = float(q.w)

    if not all(math.isfinite(v) for v in (x, y, z, w)):
        return None

    norm = math.sqrt(x*x + y*y + z*z + w*w)

    if norm < 1e-9:
        return None

    x /= norm
    y /= norm
    z /= norm
    w /= norm

    roll = math.atan2(
        2.0 * (w*x + y*z),
        1.0 - 2.0 * (x*x + y*y)
    )

    sin_pitch = 2.0 * (w*y - z*x)

    pitch = math.asin(
        max(-1.0, min(1.0, sin_pitch))
    )

    yaw = math.atan2(
        2.0 * (w*z + x*y),
        1.0 - 2.0 * (y*y + z*z)
    )

    return roll, pitch, yaw


def finite_or_none(value):
    """Convert non-finite numeric values to JSON-compatible None."""
    value = float(value)
    return value if math.isfinite(value) else None


class GCSBackend(Node):

    def __init__(self):
        super().__init__('gcs_backend')

        self.status = SubsystemStatusPublisher(self, "gcs_backend")

        self.sequence_number = 0

        # Configurable UDP destination.
        self.declare_parameter(
            'udp_destination_ip',
            '255.255.255.255'
        )

        self.declare_parameter(
            'udp_destination_port',
            5005
        )

        destination_ip = (
            self.get_parameter('udp_destination_ip')
            .value
        )

        destination_port = (
            self.get_parameter('udp_destination_port')
            .value
        )

        if not 1 <= destination_port <= 65535:
            raise ValueError('UDP port must be between 1 and 65535')

        self.udp_sender = UdpTelemetrySender(
            destination_ip=destination_ip,
            destination_port=destination_port
        )

        # Subscribe to aircraft telemetry.
        self.state_subscriber = self.create_subscription(
            DroneState,
            '/drone/state',
            self.state_callback,
            10
        )

        # Health-monitor event subscription
        health_event_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.health_event_sequence = 0

        self.health_event_subscriber = self.create_subscription(
            SubsystemStatus,
            '/system/health_events',
            self.health_event_callback,
            health_event_qos,
        )

        # Mission state subscription
        mission_state_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.mission_state_sequence = 0

        self.mission_state_subscriber = self.create_subscription(
            MissionState,
            '/mission/state',
            self.mission_state_callback,
            mission_state_qos,
        )

        self.status.publish(SubsystemStatus.INITIALIZED,
                            "GCS backend initialized successfully. "f'Broadcasting to {destination_ip}:{destination_port}')
        self.get_logger().info(
            f'GCS backend started. '
            f'Broadcasting to {destination_ip}:{destination_port}'
        )

    def health_event_callback(self, msg: SubsystemStatus):
        """Forward health-monitor events to the GCS."""

        self.health_event_sequence += 1

        state_names = {
            SubsystemStatus.NOT_STARTED: 'NOT_STARTED',
            SubsystemStatus.STARTING: 'STARTING',
            SubsystemStatus.INITIALIZED: 'INITIALIZED',
            SubsystemStatus.FAILED: 'FAILED',
        }

        event_packet = {
            'type': 'system_event',
            'protocol_version': 1,
            'seq': self.health_event_sequence,

            'source_stamp': {
                'sec': msg.header.stamp.sec,
                'nanosec': msg.header.stamp.nanosec,
            },

            'subsystem': msg.subsystem,
            'state': state_names.get(msg.state, 'UNKNOWN'),
            'state_code': int(msg.state),
            'message': msg.message,
        }

        try:
            self.udp_sender.send(event_packet)
        except OSError as error:
            self.get_logger().error(
                f'Health event UDP transmission failed: {error}')

    def state_callback(self, msg: DroneState):
        """Convert incoming ROS telemetry into a UDP JSON packet."""
        self.sequence_number += 1

        telemetry = {
            'type': 'telemetry',
            'protocol_version': 1,
            'seq': self.sequence_number,

            'source_stamp': {
                'sec': msg.header.stamp.sec,
                'nanosec': msg.header.stamp.nanosec
            },
            'mode': msg.flight_mode,
            'armed': bool(msg.armed),
            'connected': bool(msg.connected),
            # Battery details
            'battery_voltage_v': finite_or_none(msg.battery_voltage_v),
            'battery_current_a': finite_or_none(msg.battery_current_a),

            # Local flight kinematics
            'local_altitude_m': finite_or_none(msg.local_altitude_m),
            'horizontal_speed_mps': finite_or_none(msg.horizontal_speed_mps),
            'vertical_speed_mps': finite_or_none(msg.vertical_speed_mps),

            # Arming checks
            'arming_checks_status': int(msg.arming_checks_status),
            'prearm_message': msg.prearm_message,
        }

        # Convert orientation.
        attitude = quaternion_to_euler(msg.orientation)

        if attitude is not None:
            roll, pitch, yaw = attitude

            telemetry.update({
                'heading': math.degrees(yaw) % 360.0,
                'pitch': math.degrees(pitch),
                'roll': math.degrees(roll)
            })

        # Battery percentage can be NaN when unavailable.
        battery = float(msg.battery_remaining_pct)

        if math.isfinite(battery):
            telemetry['battPct'] = battery

        try:
            self.udp_sender.send(telemetry)

        except OSError as error:
            self.get_logger().error(f'UDP transmission failed: {error}')

    def mission_state_callback(self, msg: MissionState):
        """Forward mission state snapshots to the GCS."""

        self.mission_state_sequence += 1

        phase_names = {
            MissionState.INITIALIZATION: 'INITIALIZATION',
            MissionState.SYSTEM_CHECK: 'SYSTEM_CHECK',
            MissionState.READY: 'READY',
            MissionState.ARMING: 'ARMING',
            MissionState.TAKEOFF: 'TAKEOFF',
            MissionState.MISSION_ACTIVE: 'MISSION_ACTIVE',
            MissionState.MISSION_TERMINATION: 'MISSION_TERMINATION',
            MissionState.RECOVERY_DECISION: 'RECOVERY_DECISION',
            MissionState.RETURN: 'RETURN',
            MissionState.ALTERNATE_LANDING: 'ALTERNATE_LANDING',
            MissionState.LANDING: 'LANDING',
            MissionState.COMPLETE: 'COMPLETE',
        }

        phase_name = phase_names.get(msg.phase, f'UNKNOWN_{msg.phase}')

        mission_packet = {
            'type': 'mission_state',
            'protocol_version': 1,
            'seq': self.mission_state_sequence,

            'source_stamp': {
                'sec': msg.header.stamp.sec,
                'nanosec': msg.header.stamp.nanosec,
            },

            'mission_id': msg.mission_id,
            'phase': phase_name,
            'phase_code': int(msg.phase),

            'state_revision': int(msg.state_revision),
            'mission_active': bool(msg.mission_active),

            'status_text': msg.status_text,
            'transition_reason': msg.transition_reason,
        }

        try:
            self.udp_sender.send(mission_packet)

        except OSError as error:
            self.get_logger().error(
                f'Mission state UDP transmission failed: {error}')


def main(args=None):
    rclpy.init(args=args)

    node = GCSBackend()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.udp_sender.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
