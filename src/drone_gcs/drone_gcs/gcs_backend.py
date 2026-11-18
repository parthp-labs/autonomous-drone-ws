import math

import rclpy
from rclpy.node import Node

from drone_interfaces.msg import DroneState

from drone_gcs.udp_transport import UdpTelemetrySender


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

        self.get_logger().info(
            f'GCS backend started. '
            f'Broadcasting to {destination_ip}:{destination_port}'
        )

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
            self.get_logger().error(
                f'UDP transmission failed: {error}'
            )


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
