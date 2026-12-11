import math

import rclpy
from rclpy.node import Node

from drone_gcs.udp_transport import UdpTelemetrySender
from drone_common.subsystem_status import SubsystemStatusPublisher
from drone_interfaces.msg import DroneState, SubsystemStatus, MissionState
from drone_interfaces.srv import SetMissionConfig

from std_srvs.srv import Trigger

from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)

import json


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
        self.gcs_working = False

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

        # Mission configuration service
        self.set_config_client = self.create_client(
            SetMissionConfig, '/mission/set_config')
        self.pending_config_requests = set()
        
        # Operator-authorized READY service
        self.ready_client = self.create_client(
            Trigger, '/mission/ready')
        self.pending_ready_requests = set()
        
        # Operator-authorized ARM service
        self.start_arm_client = self.create_client(
            Trigger, '/mission/arm')
        self.pending_arm_requests = set()

        # Operator-authorized takeoff service
        self.start_takeoff_client = self.create_client(
            Trigger, '/mission/takeoff')
        self.pending_takeoff_requests = set()

        # Incoming GCS command handling
        self.declare_parameter('command_poll_interval_sec', 0.1)

        self.command_poll_interval = float(
            self.get_parameter('command_poll_interval_sec').value)

        if self.command_poll_interval <= 0:
            raise ValueError("Command polling interval must be positive")

        self.current_mission_phase = None
        self.command_poll_timer = None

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
            self.mark_working()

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

        # Enable command reception only during READY.
        self.current_mission_phase = int(msg.phase)

        if msg.phase in (MissionState.READY, MissionState.ARMING, MissionState.TAKEOFF):
            if not self.command_poll_timer:
                self.get_logger().info("Starting poll for READY command")
                self.start_command_polling()
        else:
            self.stop_command_polling()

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

    def start_command_polling(self):
        """Start receiving GCS commands."""

        if self.command_poll_timer is not None:
            return

        # Discard commands that arrived before this phase.
        while self.udp_sender.receive() is not None:
            pass

        self.command_poll_timer = self.create_timer(
            self.command_poll_interval, self.poll_udp_commands)

        self.get_logger().info("GCS command reception enabled")

    def stop_command_polling(self):
        """Stop receiving GCS commands."""

        if self.command_poll_timer is None:
            return

        self.destroy_timer(self.command_poll_timer)
        self.command_poll_timer = None

        self.get_logger().info("GCS command reception disabled")

    def poll_udp_commands(self):
        """Poll for incoming UDP commands while READY."""

        if self.current_mission_phase not in (MissionState.READY, MissionState.ARMING, MissionState.TAKEOFF):
            self.stop_command_polling()
            return

        # Process a bounded number of packets per timer invocation.
        for _ in range(32):
            received = self.udp_sender.receive()

            if received is None:
                break

            payload, remote_address = received

            decoded_payload = payload.decode('utf-8', errors='replace')

            self.get_logger().info(
                f"UDP packet received from {remote_address}: {decoded_payload}")

            self.handle_udp_command(payload, remote_address)

    def handle_udp_command(self, payload, remote_address):
        """Decode and inspect an incoming GCS command."""
        self.get_logger().info("Handling")

        try:
            packet = json.loads(payload.decode('utf-8'))

        except (UnicodeDecodeError, json.JSONDecodeError) as error:
            self.get_logger().warning(f"Invalid UDP command packet: {error}")
            return

        if not isinstance(packet, dict):
            self.get_logger().warning("Ignoring UDP packet: expected a JSON object")
            return

        if packet.get('type') != 'command':
            self.get_logger().warning(
                f"Ignoring unsupported packet type: {packet.get('type')}")
            return

        command = packet.get('cmd')
        request_id = packet.get('request_id')

        if command in ('set_mission_config', 'SET_MISSION_CONFIG'):
            if self.current_mission_phase != MissionState.READY:
                self.send_command_response(
                    remote_address, request_id, False, 'Mission configuration is only accepted during READY')
                return
            self.handle_set_config_command(packet, remote_address)
        elif command in ('ready', 'READY'):
            self.handle_ready_command(packet, remote_address)
        elif command in ('start_takeoff', 'START_TAKEOFF'):
            if self.current_mission_phase != MissionState.TAKEOFF:
                self.send_takeoff_command_response(
                    remote_address, request_id, False, 'Takeoff is only authorized during TAKEOFF')
                return

            self.handle_start_takeoff_command(packet, remote_address)
        elif command in ('start_arm', 'START_ARM'):
            if self.current_mission_phase != MissionState.ARMING:
                self.send_arm_command_response(
                    remote_address,
                    request_id,
                    False,
                    'Arming is only authorized during ARM stage'
                )
                return

            self.handle_start_arm_command(packet, remote_address)
        else:
            self.get_logger().warning(f'Unsupported GCS command : {command}')

        self.get_logger().info(
            f"Mission configuration command received "
            f"from {remote_address}: {packet}"
        )

    def handle_set_config_command(self, packet, remote_address):
        """Forward mission configuration to the mission manager."""

        request_id = packet.get('request_id')

        if not isinstance(request_id, str) or not request_id.strip():
            self.send_command_response(
                remote_address, None, False, 'A valid request_id is required')
            return

        request_key = (remote_address, request_id)

        if request_key in self.pending_config_requests:
            self.get_logger().warning(
                f'Duplicate pending configuration request: {request_id}')
            return

        # Confirm the ROS service is available.
        if not self.set_config_client.service_is_ready():
            self.send_command_response(
                remote_address, request_id, False, 'Mission configuration service is unavailable')
            return

        try:
            request = SetMissionConfig.Request()

            request.request_id = request_id
            request.exploration_altitude_m = float(
                packet['exploration_altitude_m']
            )
            request.mission_duration_sec = int(
                packet['mission_duration_sec']
            )

            self.pending_config_requests.add(request_key)

            future = self.set_config_client.call_async(request)

            future.add_done_callback(
                lambda completed_future: self.set_config_response_callback(
                    completed_future, remote_address, request_id, request_key
                )
            )

            self.get_logger().info(
                f'Forwarded mission configuration request: {request_id}'
            )

        except (KeyError, TypeError, ValueError, OverflowError) as error:
            self.send_command_response(
                remote_address, request_id, False,
                f'Invalid configuration packet: {error}',
            )

    def set_config_response_callback(self, future, remote_address, request_id, request_key):
        """Handle the mission manager's configuration response."""

        try:
            response = future.result()

            self.send_command_response(
                remote_address,
                request_id,
                response.accepted,
                response.message,
                response.config_revision,
            )

        except Exception as error:
            self.get_logger().error(
                f'Mission configuration service failed: {error}')

            self.send_command_response(
                remote_address,
                request_id,
                False,
                'Mission manager service call failed',
            )

        finally:
            self.pending_config_requests.discard(request_key)

    def handle_ready_command(self, packet, remote_address):
        """Forward operator READY authorization to Mission Manager."""

        request_id = packet.get('request_id')

        if not isinstance(request_id, str) or not request_id.strip():
            self.send_ready_command_response(remote_address, None, False, 'A valid request_id is required')
            return

        # READY authorization is valid only in the READY phase.
        if self.current_mission_phase != MissionState.READY:
            self.send_ready_command_response(remote_address, request_id, False, 'READY authorization is only accepted during READY')
            return

        request_key = (remote_address, request_id)

        if request_key in self.pending_ready_requests:
            self.send_ready_command_response(remote_address,request_id,False,'This READY request is already pending')
            return

        if not self.ready_client.service_is_ready():
            self.send_ready_command_response(remote_address,request_id,False,'Mission Manager READY service is unavailable')
            return

        try:
            request = Trigger.Request()

            self.pending_ready_requests.add(request_key)

            future = self.ready_client.call_async(request)

            future.add_done_callback(
                lambda completed_future:
                    self.ready_response_callback(completed_future, remote_address, request_id, request_key)
            )

            self.get_logger().info(
                f'Operator READY authorization forwarded: {request_id}'
            )

        except Exception as error:
            self.pending_ready_requests.discard(request_key)

            self.send_ready_command_response(remote_address, request_id, False, f'Failed to submit READY authorization: {error}')
    
    def ready_response_callback(self, future, remote_address, request_id, request_key):
        """Handle Mission Manager's READY authorization response."""

        try:
            response = future.result()

            self.send_ready_command_response( remote_address,request_id,response.success,response.message)
            self.get_logger().info(f'READY authorization response: {response.message}')
        except Exception as error:
            self.get_logger().error(f'READY authorization service failed: {error}')

            self.send_ready_command_response(remote_address, request_id, False, 'Mission Manager READY service call failed',)
        finally:
            self.pending_ready_requests.discard(request_key)
    
    def send_ready_command_response(self, remote_address, request_id, accepted, message):
        """Send READY authorization result back to GCS."""

        response_packet = {
            'type': 'command_response',
            'protocol_version': 1,
            'cmd': 'ready',
            'request_id': request_id,
            'accepted': bool(accepted),
            'message': message,
        }

        try:
            self.udp_sender.send_to(response_packet, remote_address)

        except OSError as error:
            self.get_logger().error(f'Failed to send READY response: {error}')
    
    def send_command_response(
        self,
        remote_address,
        request_id,
        accepted,
        message,
        config_revision=0,
    ):
        """Send the service result back to the GCS server."""

        response_packet = {
            'type': 'command_response',
            'protocol_version': 1,
            'cmd': 'set_mission_config',
            'request_id': request_id,
            'accepted': bool(accepted),
            'message': message,
            'config_revision': int(config_revision),
        }

        try:
            self.udp_sender.send_to(response_packet, remote_address)

        except OSError as error:
            self.get_logger().error(
                f'Failed to send command response to GCS: {error}'
            )

    def handle_start_arm_command(self, packet, remote_address):
        """Forward operator-authorized ARM request to Mission Manager."""

        request_id = packet.get('request_id')

        if not isinstance(request_id, str) or not request_id.strip():
            self.send_arm_command_response(
                remote_address, None, False,
                'A valid request_id is required')
            return

        request_key = (remote_address, request_id)

        if request_key in self.pending_arm_requests:
            self.send_arm_command_response(
                remote_address, request_id, False,
                'This ARM request is already pending')
            return

        if not self.start_arm_client.service_is_ready():
            self.send_arm_command_response(
                remote_address, request_id, False,
                'Mission Manager ARM service is unavailable')
            return

        try:
            request = Trigger.Request()

            self.pending_arm_requests.add(request_key)

            future = self.start_arm_client.call_async(request)

            future.add_done_callback(
                lambda completed_future:
                    self.start_arm_response_callback(
                        completed_future,
                        remote_address,
                        request_id,
                        request_key
                    )
            )

            self.get_logger().info(
                f'Operator ARM authorization forwarded: {request_id}'
            )

        except Exception as error:
            self.pending_arm_requests.discard(request_key)

            self.send_arm_command_response(
                remote_address,
                request_id,
                False,
                f'Failed to submit ARM authorization: {error}'
            )

    def start_arm_response_callback(self, future, remote_address, request_id, request_key):
        """Handle Mission Manager's ARM authorization response."""

        try:
            response = future.result()

            self.send_arm_command_response(
                remote_address,
                request_id,
                response.success,
                response.message
            )

            self.get_logger().info(
                f'ARM authorization response: {response.message}'
            )

        except Exception as error:
            self.get_logger().error(
                f'ARM authorization service failed: {error}'
            )

            self.send_arm_command_response(
                remote_address,
                request_id,
                False,
                'Mission Manager ARM service call failed'
            )

        finally:
            self.pending_arm_requests.discard(request_key)

    def send_arm_command_response(
        self, remote_address, request_id, accepted, message
    ):
        """Send ARM authorization result back to GCS."""

        response_packet = {
            'type': 'command_response',
            'protocol_version': 1,
            'cmd': 'start_arm',
            'request_id': request_id,
            'accepted': bool(accepted),
            'message': message,
        }

        try:
            self.udp_sender.send_to(response_packet, remote_address)

        except OSError as error:
            self.get_logger().error(
                f'Failed to send ARM response: {error}'
            )

    def handle_start_takeoff_command(self, packet, remote_address):
        """Forward operator-authorized takeoff to Mission Manager."""

        request_id = packet.get('request_id')

        if not isinstance(request_id, str) or not request_id.strip():
            self.send_takeoff_command_response(
                remote_address, None, False, 'A valid request_id is required')
            return

        request_key = (remote_address, request_id)

        if request_key in self.pending_takeoff_requests:
            self.send_takeoff_command_response(
                remote_address, request_id, False, 'This takeoff request is already pending')
            return

        if not self.start_takeoff_client.service_is_ready():
            self.send_takeoff_command_response(
                remote_address, request_id, False, 'Mission Manager takeoff service is unavailable')
            return

        try:
            request = Trigger.Request()

            self.pending_takeoff_requests.add(request_key)

            future = self.start_takeoff_client.call_async(request)

            future.add_done_callback(
                lambda completed_future:
                    self.start_takeoff_response_callback(
                        completed_future,
                        remote_address,
                        request_id,
                        request_key,
                    )
            )

            self.get_logger().info(
                f'Operator takeoff authorization forwarded: {request_id}')

        except Exception as error:
            self.pending_takeoff_requests.discard(request_key)

            self.send_takeoff_command_response(
                remote_address, request_id, False, f'Failed to submit takeoff authorization: {error}')

    def start_takeoff_response_callback(self, future, remote_address, request_id, request_key):
        """Handle Mission Manager's takeoff authorization response."""

        try:
            response = future.result()

            self.send_takeoff_command_response(
                remote_address, request_id, response.success, response.message)

        except Exception as error:
            self.get_logger().error(
                f'Takeoff authorization service failed: {error}')

            self.send_takeoff_command_response(
                remote_address,
                request_id,
                False,
                'Mission Manager takeoff service call failed',
            )

        finally:
            self.pending_takeoff_requests.discard(request_key)

    def send_takeoff_command_response(self, remote_address, request_id, accepted, message):
        response_packet = {
            'type': 'command_response',
            'protocol_version': 1,
            'cmd': 'start_takeoff',
            'request_id': request_id,
            'accepted': bool(accepted),
            'message': message,
        }

        try:
            self.udp_sender.send_to(response_packet, remote_address)

        except OSError as error:
            self.get_logger().error(
                f'Failed to send takeoff response: {error}')

    def mark_working(self):
        if self.gcs_working:
            return

        self.gcs_working = True

        self.status.publish(SubsystemStatus.WORKING,"GCS backend is actively communicating")

        self.get_logger().info("GCS backend is now WORKING")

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
