import math
import time
from pymavlink import mavutil


def flu_to_frd_velocity(command_values):
    """
    Convert ROS 2 FLU Twist command into ArduPilot FRD setpoint.

    Input:
        (linear_x, linear_y, linear_z, angular_x, angular_y, angular_z)
    Output:
        (vx, vy, vz, yaw_rate) in FRD
    """

    if len(command_values) != 6:
        raise ValueError("Expected six Twist components")

    if not all(math.isfinite(v) for v in command_values):
        raise ValueError("Velocity components must be finite")

    vx, vy, vz, roll_rate, pitch_rate, yaw_rate = command_values

    # SET_POSITION_TARGET_LOCAL_NED supports yaw rate,
    # not independent roll and pitch rates.
    if not math.isclose(roll_rate, 0.0, abs_tol=1e-9):
        raise ValueError("Roll rate commands are unsupported")

    if not math.isclose(pitch_rate, 0.0, abs_tol=1e-9):
        raise ValueError("Pitch rate commands are unsupported")

    return (
        vx,        # Forward
        -vy,       # Left -> Right
        -vz,       # Up -> Down
        -yaw_rate  # ROS CCW -> MAVLink clockwise
    )


class MavlinkBackend:
    """Receive telemetry from an ArduPilot MAVLink connection."""

    def __init__(self, connection_string):
        self.connection = mavutil.mavlink_connection(connection_string)

        self.attitude_rpy = (0.0, 0.0, 0.0)
        self.flight_mode = 'UNKNOWN'
        self.armed = False
        self.connected = False
        self.battery_remaining_pct = float('nan')

        self.last_heartbeat_time = None
        self.heartbeat_timeout_sec = 3.0

    def connect(self, timeout=10):
        heartbeat = self.connection.wait_heartbeat(timeout=timeout)

        if heartbeat is None:
            return False

        self.connected = True
        self._update_heartbeat(heartbeat)
        return True

    def read_telemetry(self):
        message = self.connection.recv_match(
            type=[
                'HEARTBEAT',
                'ATTITUDE',
                'SYS_STATUS',
                'BATTERY_STATUS',
            ],
            blocking=False,
        )

        self._check_heartbeat_timeout()

        if message is None:
            return

        message_type = message.get_type()

        if message_type == 'HEARTBEAT':
            self._update_heartbeat(message)

        elif message_type == 'ATTITUDE':
            values = (message.roll, message.pitch, message.yaw)

            if all(math.isfinite(value) for value in values):
                self.attitude_rpy = values

        elif message_type == 'SYS_STATUS':
            remaining = message.battery_remaining

            if remaining >= 0:
                self.battery_remaining_pct = float(remaining)

        elif message_type == 'BATTERY_STATUS':
            remaining = message.battery_remaining

            if remaining >= 0:
                self.battery_remaining_pct = float(remaining)

    def _update_heartbeat(self, heartbeat):
        self.last_heartbeat_time = time.monotonic()
        self.connected = True
        self.armed = bool(
            heartbeat.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
        )
        self.flight_mode = mavutil.mode_string_v10(heartbeat)

    def _check_heartbeat_timeout(self):
        if self.last_heartbeat_time is None:
            self.connected = False
            return

        elapsed = time.monotonic() - self.last_heartbeat_time

        if elapsed > self.heartbeat_timeout_sec:
            self.connected = False

    def send_velocity_setpoint(self, vx, vy, vz, yaw_rate):
        # Safety checks
        if not self.connected:
            raise RuntimeError("MAVLink vehicle is disconnected")

        if not self.armed:
            raise RuntimeError("Vehicle must be armed")

        if self.flight_mode != 'GUIDED':
            raise RuntimeError("Vehicle must be in GUIDED mode")

        values = (vx, vy, vz, yaw_rate)

        if not all(math.isfinite(value) for value in values):
            raise ValueError("Setpoint values must be finite")

        # Send velocity setpoint
        self.connection.mav.set_position_target_local_ned_send(
            int(time.monotonic() * 1000) & 0xFFFFFFFF,
            self.connection.target_system,
            self.connection.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
            0x05C7,
            0.0, 0.0, 0.0,       # Position: ignored
            vx, vy, vz,          # Velocity: enabled
            0.0, 0.0, 0.0,       # Acceleration: ignored
            0.0,                 # Yaw: ignored
            yaw_rate             # Yaw rate: enabled
        )

    def request_flight_mode(self, mode):
        """Request an ArduCopter flight-mode change."""
        if not self.connected:
            raise RuntimeError("MAVLink vehicle is disconnected")

        mode_mapping = mavutil.mode_mapping_acm

        if mode not in mode_mapping.values():
            raise ValueError(f"Unsupported ArduCopter mode: {mode}")

        self.connection.set_mode_apm(mode)

    def close(self):
        self.connected = False
        self.connection.close()
