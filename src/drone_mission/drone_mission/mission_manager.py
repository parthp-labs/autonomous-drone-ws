import rclpy

from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)

from drone_interfaces.msg import MissionState
from drone_interfaces.msg import SubsystemStatus
from drone_interfaces.msg import DroneState

from drone_interfaces.srv import SetMissionConfig, Takeoff
from std_srvs.srv import Trigger

from drone_common.subsystem_status import SubsystemStatusPublisher

import math


class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager')
        self.status = SubsystemStatusPublisher(self, "mission_manager")

        # --------------------------------
        # Mission configuration
        # --------------------------------
        self.mission_config = None
        self.config_revision = 0

        # --------------------------------
        # Internal mission state
        # --------------------------------
        self.current_phase = MissionState.INITIALIZATION
        self.state_revision = 0

        self.mission_id = ""
        self.mission_active = False

        self.status_text = "Mission manager initializing"
        self.transition_reason = "Node startup"

        self.vehicle_local_altitude_m = float('nan')

        self.declare_parameter(
            'required_subsystems',
            [
                'mavlink',
                'camera',
                'perception',
                'gcs_backend',
                'camera_streamer',
            ],
        )
        self.required_subsystems = set(
            self.get_parameter('required_subsystems').value)

        # --------------------------------
        # ROS communication interfaces
        # --------------------------------
        state_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.state_publisher = self.create_publisher(
            MissionState,
            '/mission/state',
            state_qos,
        )

        # --------------------------------
        # Subsystem status monitoring
        # ---------------------------------

        self.subsystem_statuses = {}

        subsystem_status_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.subsystem_status_subscriber = self.create_subscription(
            SubsystemStatus,
            '/system/subsystem_status',
            self.subsystem_status_callback,
            subsystem_status_qos,
        )
        
        self.health_event_subscriber = self.create_subscription(
            SubsystemStatus,
            '/system/health_events',
            self.health_event_callback,
            subsystem_status_qos,
        )

        # Flight controller telemetry
        self.drone_state_subscriber = self.create_subscription(
            DroneState,
            '/drone/state',
            self.drone_state_callback,
            10,
        )

        # --------------------------------
        # Mission configuration service
        # --------------------------------
        self.config_service = self.create_service(
            SetMissionConfig,
            '/mission/set_config',
            self.set_mission_config_callback,
        )
        
        self.ready_service = self.create_service(
            Trigger,
            '/mission/ready',
            self.ready_callback,
        )

        self.arm_service = self.create_service(
            Trigger,
            '/mission/arm',
            self.start_arm_callback,
        )

        self.start_takeoff_service = self.create_service(
            Trigger,
            '/mission/takeoff',
            self.start_takeoff_callback,
        )

        # --------------------------------
        # Publish initial state
        # --------------------------------
        self.publish_state()

        # Periodically publish the latest state.
        self.state_timer = self.create_timer(1.0, self.publish_state)

        # --------------------------------
        # System check timer configuration
        # --------------------------------
        self.declare_parameter('system_check_interval_sec', 2.0)

        self.system_check_interval = float(
            self.get_parameter('system_check_interval_sec').value)

        if self.system_check_interval <= 0:
            raise ValueError("System check interval must be positive")

        self.system_check_timer = None

        # MAVLink ARM service client
        self.arm_client = self.create_client(Trigger, '/mavlink/arm')
        self.takeoff_client = self.create_client(Takeoff, '/mavlink/takeoff')

        # Flight controller state
        self.vehicle_connected = False
        self.vehicle_armed = False
        self.vehicle_flight_mode = 'UNKNOWN'

        self.arm_request_pending = False
        self.arm_request_accepted = False

        self.takeoff_request_pending = False
        self.takeoff_request_accepted = False
        self.takeoff_target_altitude_m = None

        # --------------------------------
        # Initialization completed
        # --------------------------------
        self.transition_to(MissionState.SYSTEM_CHECK, "Mission manager interfaces initialized",
                           "Initialization completed successfully")

        self.status.publish(SubsystemStatus.INITIALIZED, "Mission manager initialized successfully")
        self.status.publish(SubsystemStatus.WORKING, "Mission Manager is monitoring mission state and subsystem health")
        self.get_logger().info("Mission manager initialized successfully")

    def transition_to(self, phase, status_text, reason):
        if phase == self.current_phase:
            return

        previous_phase = self.current_phase

        self.current_phase = phase
        # Start readiness evaluation when entering SYSTEM_CHECK.
        if (phase == MissionState.SYSTEM_CHECK and previous_phase != MissionState.SYSTEM_CHECK):
            self.system_check_timer = self.create_timer(
                self.system_check_interval, self.evaluate_system_readiness)

        # Stop readiness evaluation when leaving SYSTEM_CHECK.
        elif (previous_phase == MissionState.SYSTEM_CHECK and phase != MissionState.SYSTEM_CHECK):
            if self.system_check_timer is not None:
                self.system_check_timer.cancel()
                self.system_check_timer = None

        self.state_revision += 1

        self.status_text = status_text
        self.transition_reason = reason

        self.publish_state()

        self.get_logger().info(
            f"Mission transition: "
            f"{previous_phase} -> {self.current_phase} | {reason}"
        )

    def publish_state(self):
        msg = MissionState()

        msg.header.stamp = self.get_clock().now().to_msg()

        msg.phase = self.current_phase
        msg.state_revision = self.state_revision

        msg.mission_id = self.mission_id
        msg.mission_active = self.mission_active

        msg.status_text = self.status_text
        msg.transition_reason = self.transition_reason

        self.state_publisher.publish(msg)

    def subsystem_status_callback(self, msg: SubsystemStatus):
        """Store the latest status received from each subsystem."""

        state_names = {
            SubsystemStatus.NOT_STARTED: 'NOT_STARTED',
            SubsystemStatus.STARTING: 'STARTING',
            SubsystemStatus.INITIALIZED: 'INITIALIZED',
            SubsystemStatus.FAILED: 'FAILED',
            SubsystemStatus.WORKING: 'WORKING',
            SubsystemStatus.OFFLINE: 'OFFLINE',
        }

        state_name = state_names.get(
            msg.state,
            f'UNKNOWN({msg.state})'
        )

        previous = self.subsystem_statuses.get(msg.subsystem)

        self.subsystem_statuses[msg.subsystem] = {
            'state': int(msg.state),
            'state_name': state_name,
            'message': msg.message,
            'stamp': {
                'sec': msg.header.stamp.sec,
                'nanosec': msg.header.stamp.nanosec,
            },
        }

        # Avoid repeatedly logging identical reports.
        if (
            previous is not None
            and previous['state'] == msg.state
            and previous['message'] == msg.message
        ):
            return

        log_message = (
            f'Subsystem: {msg.subsystem} | '
            f'State: {state_name} | '
            f'Message: {msg.message}'
        )

        if msg.state == SubsystemStatus.FAILED:
            self.get_logger().error(log_message)
        else:
            self.get_logger().info(log_message)
            
            
        if msg.state == SubsystemStatus.FAILED:
            self.handle_subsystem_fault(msg.subsystem,'FAILED', msg.message)


    def drone_state_callback(self, msg: DroneState):
        """Track actual flight-controller state."""

        self.vehicle_connected = bool(msg.connected)
        self.vehicle_armed = bool(msg.armed)
        self.vehicle_flight_mode = msg.flight_mode.upper()
        self.vehicle_local_altitude_m = float(msg.local_altitude_m)

        # Advance only after actual arming confirmation.
        if (self.current_phase == MissionState.ARMING
            and self.vehicle_connected
            and self.vehicle_armed
                and self.vehicle_flight_mode == 'GUIDED'):

            self.arm_request_pending = False
            self.arm_request_accepted = True
            self.transition_to(MissionState.TAKEOFF, "Vehicle successfully armed",
                               "Armed state confirmed by flight controller")

    def evaluate_system_readiness(self):
        """Evaluate whether all mandatory subsystems are initialized."""

        # Only evaluate readiness during SYSTEM_CHECK.
        if self.current_phase != MissionState.SYSTEM_CHECK:
            return

        waiting_subsystems = []

        for subsystem in sorted(self.required_subsystems):
            status = self.subsystem_statuses.get(subsystem)

            if status is None:
                waiting_subsystems.append(f'{subsystem} (NO REPORT)')

            elif status['state'] not in (SubsystemStatus.INITIALIZED, SubsystemStatus.WORKING):
                waiting_subsystems.append(f"{subsystem} ({status['state_name']})")

        # At least one mandatory subsystem is not ready.
        if waiting_subsystems:
            new_status_text = ("System check: waiting for " +
                               ", ".join(waiting_subsystems))

            if self.status_text != new_status_text:
                self.status_text = new_status_text
                self.publish_state()

            return

        # Every mandatory subsystem is initialized.
        self.transition_to(
            MissionState.READY, "All required subsystems initialized", "System readiness checks passed")

    def set_mission_config_callback(self, request, response):
        """Validate and store mission configuration."""

        # Configuration is only allowed in READY.
        if self.current_phase != MissionState.READY:
            response.accepted = False
            response.message = (
                "Mission configuration can only be changed in READY")
            response.config_revision = self.config_revision
            return response

        request_id = request.request_id.strip()
        altitude = float(request.exploration_altitude_m)
        duration = int(request.mission_duration_sec)

        # Validate request ID.
        if not request_id:
            response.accepted = False
            response.message = "Request ID cannot be empty"

        # Validate exploration altitude.
        elif not math.isfinite(altitude) or altitude <= 0:
            response.accepted = False
            response.message = (
                "Exploration altitude must be a positive finite value"
            )

        # Validate mission duration.
        elif duration <= 0:
            response.accepted = False
            response.message = "Mission duration must be greater than zero"

        else:
            # Store only after all validation succeeds.
            self.config_revision += 1

            self.mission_config = {
                'request_id': request_id,
                'exploration_altitude_m': altitude,
                'mission_duration_sec': duration,
                'config_revision': self.config_revision,
            }

            response.accepted = True
            response.message = "Mission configuration accepted"

            self.status_text = "Mission configuration accepted"
            self.transition_reason = (f"Configuration {request_id} accepted")
            
            self.publish_state()

            self.get_logger().info(
                f"Mission configuration accepted: "
                f"altitude={altitude}m, "
                f"duration={duration}s, "
                f"revision={self.config_revision}"
            )
            self.transition_to(MissionState.READY, "All required subsystems initialized", "System readiness checks passed")

        response.config_revision = self.config_revision

        if not response.accepted:
            self.get_logger().warning(
                f"Mission configuration rejected: {response.message}")
            return response
                    
        return response

    def arm_response_callback(self, future):
        """Handle the MAVLink ARM service response."""

        self.arm_request_pending = False
        if self.current_phase != MissionState.ARMING:
            return

        try:
            response = future.result()

        except Exception as error:
            self.status_text = f"ARM service communication failed: {error}"
            self.transition_reason = "MAVLink service failure"

            self.publish_state()

            self.get_logger().error(self.status_text)
            return

        if not response.success:
            self.status_text = f"Arming rejected: {response.message}"
            self.transition_reason = "MAVLink bridge rejected ARM request"

            self.publish_state()

            self.get_logger().error(self.status_text)
            return

        self.arm_request_accepted = True

        self.status_text = ("ARM command accepted; vehicle is armed")
        self.transition_reason = response.message
        self.transition_to(MissionState.TAKEOFF, "Mission is in TAKEOFF stage", "Vehicle has been successfully armed")

        self.publish_state()

        self.get_logger().info(self.status_text)

    def request_takeoff(self):
        """Request takeoff using the configured mission altitude."""

        if self.current_phase != MissionState.TAKEOFF:
            return False

        if self.mission_config is None:
            self.status_text = "Cannot take off: mission configuration missing"
            self.transition_reason = "Takeoff configuration unavailable"
            self.publish_state()
            return False

        if self.takeoff_request_pending:
            return False

        if not self.takeoff_client.service_is_ready():
            self.status_text = "MAVLink TAKEOFF service unavailable"
            self.transition_reason = "Takeoff service not ready"
            self.publish_state()
            self.get_logger().error(self.status_text)
            return False

        target_altitude = float(self.mission_config['exploration_altitude_m'])
        self.get_logger().info(f"Climbing till {target_altitude}")
        request = Takeoff.Request()
        request.target_altitude_m = target_altitude

        self.takeoff_target_altitude_m = target_altitude
        self.takeoff_request_pending = True
        self.takeoff_request_accepted = False

        self.status_text = (f"Requesting takeoff to {target_altitude:.2f} m")
        self.transition_reason = "ARMING successfully completed"
        self.publish_state()

        try:
            future = self.takeoff_client.call_async(request)
            future.add_done_callback(self.takeoff_response_callback)

        except Exception as error:
            self.takeoff_request_pending = False
            self.status_text = f"TAKEOFF request failed: {error}"
            self.transition_reason = "MAVLink service invocation failed"
            self.publish_state()
            self.get_logger().error(self.status_text)
            return False

        return True

    def takeoff_response_callback(self, future):
        """Handle the MAVLink TAKEOFF service response."""

        self.takeoff_request_pending = False

        if self.current_phase != MissionState.TAKEOFF:
            return

        try:
            response = future.result()
        except Exception as error:
            self.status_text = f"TAKEOFF service communication failed: {error}"
            self.transition_reason = "MAVLink service failure"
            self.publish_state()
            self.get_logger().error(self.status_text)
            return

        if not response.accepted:
            self.status_text = f"Takeoff rejected: {response.message}"
            self.transition_reason = "MAVLink bridge rejected TAKEOFF request"
            self.publish_state()
            self.get_logger().error(self.status_text)
            return

        self.takeoff_request_accepted = True

        self.status_text = (
            f"Takeoff command transmitted; "
            f"climbing to {self.takeoff_target_altitude_m:.2f} m"
        )
        self.transition_reason = response.message
        self.publish_state()

        self.get_logger().info(self.status_text)

    def start_takeoff_callback(self, request, response):
        """Accept explicit operator authorization for takeoff."""

        del request

        if self.current_phase != MissionState.TAKEOFF:
            response.success = False
            response.message = "Takeoff authorization is only accepted during TAKEOFF"
            return response

        if self.takeoff_request_pending or self.takeoff_request_accepted:
            response.success = False
            response.message = "A takeoff request is already pending or transmitted"
            return response

        if not (self.vehicle_connected and self.vehicle_armed and self.vehicle_flight_mode == 'GUIDED'):
            response.success = False
            response.message = "Vehicle must be connected, armed and in GUIDED mode"

            return response

        submitted = self.request_takeoff()

        response.success = submitted
        response.message = "Takeoff request submitted to MAVLink Bridge" if submitted else self.status_text

        return response

    def ready_callback(self, request, response):
        """Accept operator authorization to proceed from READY to ARMING."""

        del request

        # Verify current mission phase.
        if self.current_phase != MissionState.READY:
            response.success = False
            response.message = "READY authorization is only accepted during READY"
            return response

        # Verify existing mission configuration.
        if self.mission_config is None:
            response.success = False
            response.message = "Mission configuration is missing"
            return response

        # Revalidate required subsystem health before proceeding.
        unhealthy_subsystems = []

        for subsystem in sorted(self.required_subsystems):
            status = self.subsystem_statuses.get(subsystem)

            if status is None:
                unhealthy_subsystems.append(f"{subsystem} (NO REPORT)")

            elif status['state'] not in (
                SubsystemStatus.INITIALIZED,
                SubsystemStatus.WORKING,
            ):
                unhealthy_subsystems.append(f"{subsystem} ({status['state_name']})")

        if unhealthy_subsystems:
            response.success = False
            response.message = ("Cannot proceed to ARMING. Unhealthy subsystems: " + ", ".join(unhealthy_subsystems))
            return response

        # Accept operator authorization.
        self.transition_to(MissionState.ARMING, "GCS READY authorization accepted", "Operator authorized progression to ARMING")

        response.success = True
        response.message = "Mission authorized. Transitioned to ARMING."

        return response

    def start_arm_callback(self, request, response):
        """Accept explicit operator authorization for arming."""

        del request

        if self.current_phase != MissionState.ARMING:
            response.success = False
            response.message = "ARM authorization is only accepted during ARMING stage"
            return response

        if self.mission_config is None:
            response.success = False
            response.message = "Mission configuration is missing"
            return response

        if self.arm_request_pending or self.arm_request_accepted or self.vehicle_armed:
            response.success = False
            response.message = "An ARM request is already pending, accepted or vehicle is armed"
            return response

        submitted = self.try_start_mission()

        response.success = submitted
        response.message = ("ARM request submitted to MAVLink Bridge" if submitted else self.status_text)

        return response

    def try_start_mission(self):
        """Request vehicle arming after mission configuration."""

        if self.current_phase != MissionState.ARMING:
            self.get_logger().warning("Cannot start mission: manager is not in ARMING stage")
            return False

        # if self.mission_config is None:
        #     self.get_logger().warning("Cannot start mission: configuration is missing")
        #     return False

        # if self.arm_request_pending:
        #     self.get_logger().warning("An ARM request is already pending")
        #     return False

        # Verify actual vehicle connection.
        if not self.vehicle_connected:
            self.status_text = "Cannot arm: flight controller disconnected"
            self.transition_reason = "MAVLink connection unavailable"
            self.publish_state()
            return False

        if not self.arm_client.service_is_ready():
            self.status_text = "Waiting for MAVLink ARM service"
            self.transition_reason = "ARM service unavailable"
            self.publish_state()
            return False

        # Mark request as pending before sending it.
        self.arm_request_pending = True
        self.arm_request_accepted = False

        # # Publish ARMING immediately.
        # self.transition_to(
        #     MissionState.ARMING,
        #     "Requesting vehicle arming",
        #     "Mission configuration validated",
        # )

        request = Trigger.Request()

        try:
            future = self.arm_client.call_async(request)
            future.add_done_callback(self.arm_response_callback)

        except Exception as error:
            self.arm_request_pending = False

            self.status_text = f"ARM request could not be sent: {error}"
            self.transition_reason = "MAVLink service invocation failed"

            self.publish_state()

            self.get_logger().error(f"ARM request failed: {error}")

            return False

        self.get_logger().info(
            "ARM request sent to MAVLink bridge"
        )

        return True
    
    def handle_required_subsystem_fault(self, subsystem, state_name, message):
        """Return to SYSTEM_CHECK if a required subsystem fails in READY."""

        if subsystem not in self.required_subsystems:
            return

        if self.current_phase != MissionState.READY:
            return

        self.transition_to(MissionState.SYSTEM_CHECK,f"System check required: {subsystem} is {state_name}", f"Required subsystem {subsystem} reported "f"{state_name}: {message}")

    def health_event_callback(self, msg: SubsystemStatus):
        """Handle subsystem offline and recovery events."""

        if msg.subsystem not in self.required_subsystems:
            return

        # Handle heartbeat timeout.
        if msg.state == SubsystemStatus.OFFLINE:
            self.subsystem_statuses[msg.subsystem] = {
                'state': int(msg.state),
                'state_name': 'OFFLINE',
                'message': msg.message,
                'stamp': {
                    'sec': msg.header.stamp.sec,
                    'nanosec': msg.header.stamp.nanosec,
                },
            }

            self.get_logger().error(f"{msg.subsystem} is OFFLINE: {msg.message}")

            self.handle_subsystem_fault(msg.subsystem,'OFFLINE',msg.message)

            return

        # Handle recovery after an OFFLINE event.
        if msg.state in (SubsystemStatus.INITIALIZED, SubsystemStatus.WORKING):

            previous = self.subsystem_statuses.get(msg.subsystem)

            # Only treat this as recovery if the subsystem was OFFLINE.
            if previous is None or previous['state'] != SubsystemStatus.OFFLINE:
                return

            state_name = ('WORKING' if msg.state == SubsystemStatus.WORKING else 'INITIALIZED')

            self.subsystem_statuses[msg.subsystem] = {
                'state': int(msg.state),
                'state_name': state_name,
                'message': msg.message,
                'stamp': {
                    'sec': msg.header.stamp.sec,
                    'nanosec': msg.header.stamp.nanosec,
                },
            }

            self.get_logger().info(f"{msg.subsystem} recovered: {state_name}")
            
            if self.current_phase == MissionState.SYSTEM_CHECK:
                self.evaluate_system_readiness()
        
    def handle_subsystem_fault(self, subsystem, state_name, message):
        """Dispatch subsystem faults to the appropriate stage handler."""

        if subsystem not in self.required_subsystems:
            return

        # SYSTEM_CHECK already handles unhealthy subsystem states
        # through evaluate_system_readiness().
        if self.current_phase == MissionState.SYSTEM_CHECK:
            return

        fault_handlers = {
            MissionState.READY: self.handle_ready_fault,
        }

        handler = fault_handlers.get(self.current_phase)

        if handler is None:
            self.get_logger().warning(f"Fault in {subsystem} ({state_name}) during "f"mission phase {self.current_phase}.""No stage-specific fault policy implemented yet.")
            return

        handler(subsystem, state_name, message)
    
    def handle_ready_fault(self, subsystem, state_name, message):
        """Handle required subsystem failures during READY."""

        if self.current_phase != MissionState.READY:
            return

        self.transition_to(MissionState.SYSTEM_CHECK, f"System check required: {subsystem} is {state_name}", f"Required subsystem {subsystem} reported " f"{state_name}: {message}")

def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
