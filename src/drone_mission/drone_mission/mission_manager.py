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
from drone_common.subsystem_status import SubsystemStatusPublisher


class MissionManager(Node):

    def __init__(self):
        super().__init__('mission_manager')
        self.status = SubsystemStatusPublisher(self, "mission_manager")

        # --------------------------------
        # Internal mission state
        # --------------------------------
        self.current_phase = MissionState.INITIALIZATION
        self.state_revision = 0

        self.mission_id = ""
        self.mission_active = False

        self.status_text = "Mission manager initializing"
        self.transition_reason = "Node startup"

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

        # --------------------------------
        # Initialization completed
        # --------------------------------
        self.transition_to(MissionState.SYSTEM_CHECK, "Mission manager interfaces initialized",
                           "Initialization completed successfully")

        self.status.publish(SubsystemStatus.INITIALIZED,
                            "Mission manager initialized successfully")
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

            elif status['state'] != SubsystemStatus.INITIALIZED:
                waiting_subsystems.append(
                    f"{subsystem} ({status['state_name']})")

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
