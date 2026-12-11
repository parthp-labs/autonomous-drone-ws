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
from drone_interfaces.msg import DroneState, SubsystemStatus

from std_srvs.srv import Trigger
from drone_interfaces.srv import Takeoff


from .mavlink_backend import MavlinkBackend, flu_to_frd_velocity
from drone_common.subsystem_status import (SubsystemStatusPublisher)


class MavlinkBridge(Node):
    def __init__(self):
        super().__init__('mavlink_bridge')

        # MAVLink connection configuration
        self.declare_parameter("connection_string", "/dev/ttyAMA0")
        self.declare_parameter("baud", 57600)

        connection_string = self.get_parameter('connection_string').value
        baud = int(self.get_parameter('baud').value)

        # Shared subsystem status publisher
        self.status = SubsystemStatusPublisher(self, "mavlink")

        self.mavlink_initialized = False
        self.mavlink_working = False

        self.declare_parameter('enable_velocity_commands', False)
        self.command_disabled_warning_logged = False

        # MAVLink telemetry backend
        self.mavlink_backend = MavlinkBackend(connection_string,baud=baud)

        self.get_logger().info(f'Connecting to ArduPilot: {connection_string}')

        try:
            connected = self.mavlink_backend.connect(timeout=10)
        except Exception as exc:
            connected = False
            connection_error = str(exc)
        else:
            connection_error = "Failed to receive ArduPilot heartbeat"

        if connected:
            self.mavlink_initialized = True

            self.status.publish(SubsystemStatus.INITIALIZED,
                                "MAVLink connection established; heartbeat received")
            self.get_logger().info(
                f"Connected to ArduPilot | Mode: "f"{self.mavlink_backend.flight_mode}")
        else:
            self.status.publish(SubsystemStatus.FAILED, connection_error)
            self.get_logger().error(
                f"MAVLink initialization failed: {connection_error}")

        # Monotonic clock for watchdog timer
        self.declare_parameter('command_timeout_sec', 0.5)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.command_timeout_sec = float(
            self.get_parameter('command_timeout_sec').value)

        self.last_valid_command_time = None
        self.watchdog_expired = False
        self.brake_mode_confirmed = False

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

        # Services
        self.arm_service = self.create_service(
            Trigger, '/mavlink/arm', self.arm_callback)

        self.takeoff_service = self.create_service(
            Takeoff, '/mavlink/takeoff', self.takeoff_callback)

    def cmd_vel_callback(self, msg: TwistStamped):
        if msg.header.frame_id != 'base_link':
            self.get_logger().warning(
                f'Rejected command: expected base_link, '
                f'received {msg.header.frame_id}'
            )
            return

        # Ignoring commands once watchdog expires
        if self.watchdog_expired:
            self.get_logger().warning(
                'Velocity command rejected: watchdog expired; ''explicit recovery is required.')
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

        # Command transmission disabled by default
        if not self.get_parameter('enable_velocity_commands').value:
            if not self.command_disabled_warning_logged:
                self.get_logger().warning(
                    'Velocity command transmission is disabled.'
                )
                self.command_disabled_warning_logged = True
            return

        # Convert ROS FLU command to ArduPilot FRD
        try:
            vx, vy, vz, yaw_rate = flu_to_frd_velocity(command_values)
            self.mavlink_backend.send_velocity_setpoint(vx, vy, vz, yaw_rate)
        except (ValueError, RuntimeError) as exc:
            self.get_logger().warning(f'Velocity command rejected: {exc}')
            return

        # Update watchdog only after successful transmission
        self.last_valid_command_time = self.steady_clock.now()

    def watchdog_callback(self):
        if self.last_valid_command_time is None:
            return

        if self.watchdog_expired:
            if self.mavlink_backend.flight_mode == 'BRAKE':
                if not self.brake_mode_confirmed:
                    self.brake_mode_confirmed = True
                    self.get_logger().warning('Failsafe confirmed: ArduPilot is in BRAKE mode.')
            return

        elapsed = (self.steady_clock.now() - self.last_valid_command_time)

        if elapsed.nanoseconds > self.command_timeout_sec * 1e9:
            self.watchdog_expired = True

            self.get_logger().info(
                'Navigation command stream timed out; velocity commands are now blocked.')
            self.get_logger().warning(
                f'Command watchdog expired after 'f'{elapsed.nanoseconds / 1e9:.3f} seconds')

            try:
                self.mavlink_backend.request_flight_mode('BRAKE')
                self.get_logger().warning('BRAKE mode requested; awaiting telemetry confirmation.')
            except (RuntimeError, ValueError) as exc:
                self.get_logger().error(f'Failed to request BRAKE mode: {exc}')

    def publish_telemetry(self):
        # Read available MAVLink messages
        self.mavlink_backend.read_telemetry()
        
        # Detect loss of the ArduPilot MAVLink connection.
        if not self.mavlink_backend.connected and self.mavlink_working:
            self.mavlink_working = False
            self.mavlink_initialized = False

            self.status.publish(SubsystemStatus.FAILED, "MAVLink heartbeat lost; ArduPilot connection timed out")
            self.get_logger().error("MAVLink connection lost. Subsystem reported FAILED.")

        # Detect successful initialization after a late heartbeat.
        if (self.mavlink_backend.connected and not self.mavlink_initialized):
            self.mavlink_initialized = True

            self.status.publish(SubsystemStatus.INITIALIZED,
                                "MAVLink heartbeat received")
            self.get_logger().info("MAVLink subsystem initialization completed")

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

        # Battery telemetry
        state_msg.battery_remaining_pct = (
            self.mavlink_backend.battery_remaining_pct)
        state_msg.battery_voltage_v = (self.mavlink_backend.battery_voltage_v)
        state_msg.battery_current_a = (self.mavlink_backend.battery_current_a)

        # Local flight kinematics
        state_msg.local_altitude_m = (self.mavlink_backend.local_altitude_m)
        state_msg.horizontal_speed_mps = (
            self.mavlink_backend.horizontal_speed_mps)
        state_msg.vertical_speed_mps = (
            self.mavlink_backend.vertical_speed_mps)

        # Pre-arm checks
        state_msg.arming_checks_status = (
            self.mavlink_backend.arming_checks_status)
        state_msg.prearm_message = (self.mavlink_backend.prearm_message)

        self.drone_state_publisher.publish(state_msg)
        if self.mavlink_backend.connected and not self.mavlink_working:
            self.mavlink_working = True

            self.status.publish(SubsystemStatus.WORKING, "MAVLink bridge is actively publishing drone telemetry")
            self.get_logger().info("MAVLink subsystem is now WORKING")

    def arm_callback(self, request, response):
        """Handle mission manager's ARM request."""

        del request

        try:
            response.message = self.mavlink_backend.request_arm()
            response.success = True

            self.get_logger().warning(response.message)

        except (RuntimeError, OSError) as error:
            response.success = False
            response.message = str(error)

            self.get_logger().error(
                f"ARM request rejected: {error}"
            )

        return response

    def takeoff_callback(self, request, response):
        """Handle Mission Manager's takeoff request."""

        try:
            response.message = self.mavlink_backend.request_takeoff(
                request.target_altitude_m)
            response.accepted = True

            self.get_logger().info(response.message)

        except (RuntimeError, ValueError, OSError) as error:
            response.accepted = False
            response.message = str(error)

            self.get_logger().error(f"TAKEOFF request rejected: {error}")

        return response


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
