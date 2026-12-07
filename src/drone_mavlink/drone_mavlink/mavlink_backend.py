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
    ARMING_CHECKS_UNKNOWN = 0
    ARMING_CHECKS_OK = 1
    ARMING_CHECKS_FAILED = 2
    """Receive telemetry from an ArduPilot MAVLink connection."""

    def __init__(self, connection_string, baud=57600):
        self.connection = mavutil.mavlink_connection(connection_string, baud=baud)

        self.attitude_rpy = (0.0, 0.0, 0.0)
        self.flight_mode = 'UNKNOWN'
        self.armed = False
        self.connected = False
        self.has_battery_status = False
        self.battery_remaining_pct = float('nan')

        # Battery telemetry
        self.battery_voltage_v = float('nan')
        self.battery_current_a = float('nan')

        # Local flight kinematics
        self.local_altitude_m = float('nan')
        self.horizontal_speed_mps = float('nan')
        self.vertical_speed_mps = float('nan')

        # Pre-arm checks
        self.arming_checks_status = self.ARMING_CHECKS_UNKNOWN
        self.prearm_message = ''

        # Telemetry freshness
        self.last_local_position_time = None

        # Heartbeat
        self.last_heartbeat_time = None
        self.heartbeat_timeout_sec = 3.0

    def connect(self, timeout=10):
        heartbeat = self.connection.wait_heartbeat(timeout=timeout)

        if heartbeat is None:
            return False

        self.connected = True
        self._update_heartbeat(heartbeat)
        
        # Request telemetry streams required by the backend.
        telemetry_streams = (
            (mavutil.mavlink.MAV_DATA_STREAM_EXTRA1, 10),
            (mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS, 2),
            (mavutil.mavlink.MAV_DATA_STREAM_POSITION, 5),
            (mavutil.mavlink.MAV_DATA_STREAM_EXTRA3, 2),
        )

        for stream_id, rate_hz in telemetry_streams:
            self.connection.mav.request_data_stream_send(
                self.connection.target_system,
                self.connection.target_component,
                stream_id,
                rate_hz,
                1,
            )
        return True

    def read_telemetry(self):
        while True:
            message = self.connection.recv_match(
                type=[
                    'HEARTBEAT',
                    'ATTITUDE',
                    'SYS_STATUS',
                    'BATTERY_STATUS',
                    'LOCAL_POSITION_NED',
                    'STATUSTEXT',
                ],
                blocking=False,
            )

            if message is None:
                break

            message_type = message.get_type()

            if message_type == 'HEARTBEAT':
                self._update_heartbeat(message)
            elif message_type == 'ATTITUDE':
                values = (message.roll, message.pitch, message.yaw)

                if all(math.isfinite(value) for value in values):
                    self.attitude_rpy = values
            elif message_type == 'SYS_STATUS':
                # Battery percentage
                remaining = message.battery_remaining

                if remaining >= 0:
                    self.battery_remaining_pct = float(remaining)

                # Use SYS_STATUS only as a fallback.
                if not self.has_battery_status:
                    voltage_mv = message.voltage_battery

                    # UINT16_MAX means voltage unavailable.
                    if voltage_mv != 65535 and voltage_mv > 0:
                        self.battery_voltage_v = voltage_mv / 1000.0

                    current_ca = message.current_battery

                    # -1 means current unavailable.
                    if current_ca != -1:
                        self.battery_current_a = current_ca / 100.0

                # Pre-arm health status
                prearm_mask = mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK

                checks_enabled = bool(
                    message.onboard_control_sensors_enabled & prearm_mask)
                checks_healthy = bool(
                    message.onboard_control_sensors_health & prearm_mask)

                if not checks_enabled:
                    self.arming_checks_status = self.ARMING_CHECKS_UNKNOWN

                elif checks_healthy:
                    self.arming_checks_status = self.ARMING_CHECKS_OK

                    # Clear previous failure when checks recover.
                    self.prearm_message = ''

                else:
                    self.arming_checks_status = self.ARMING_CHECKS_FAILED
            elif message_type == 'BATTERY_STATUS':
                self.has_battery_status = True

                # Battery percentage
                remaining = message.battery_remaining

                if remaining >= 0:
                    self.battery_remaining_pct = float(remaining)

                # Battery voltage
                # Each valid cell voltage is reported in millivolts.
                voltages_mv = [
                    voltage
                    for voltage in message.voltages
                    if voltage != 65535
                ]

                if voltages_mv:
                    self.battery_voltage_v = sum(voltages_mv) / 1000.0
                else:
                    self.battery_voltage_v = float('nan')

                # Battery current in centiamperes.
                current_ca = message.current_battery

                if current_ca != -1:
                    self.battery_current_a = current_ca / 100.0
                else:
                    self.battery_current_a = float('nan')
            elif message_type == 'STATUSTEXT':
                raw_text = message.text

                if isinstance(raw_text, bytes):
                    text = raw_text.decode('utf-8', errors='replace')
                else:
                    text = str(raw_text)

                text = text.split('\x00', 1)[0].strip()

                # Only retain ArduPilot pre-arm diagnostic messages.
                if text.lower().startswith('prearm:'):
                    self.prearm_message = text
            elif message_type == 'LOCAL_POSITION_NED':
                values = (message.x, message.y, message.z,
                          message.vx, message.vy, message.vz)

                if all(math.isfinite(value) for value in values):
                    # NED -> positive-up altitude
                    self.local_altitude_m = -message.z

                    # Horizontal velocity magnitude
                    self.horizontal_speed_mps = math.hypot(
                        message.vx, message.vy)

                    # NED -> positive-up vertical velocity
                    self.vertical_speed_mps = -message.vz
                    self.last_local_position_time = time.monotonic()

        # Check heartbeat freshness after processing the complete batch.
        self._check_heartbeat_timeout()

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
        
    def request_arm(self):
        """Request vehicle arming through the existing MAVLink connection."""

        if not self.connected:
            raise RuntimeError("MAVLink vehicle is disconnected")

        if self.armed:
            if self.flight_mode != 'GUIDED':
                self.request_flight_mode('GUIDED')

                return ("Vehicle already armed; GUIDED mode requested. ""Awaiting mode confirmation.")

            return "Vehicle already armed in GUIDED mode"

        # Require positively confirmed healthy pre-arm checks.
        if self.arming_checks_status != self.ARMING_CHECKS_OK:
            reason = (
                self.prearm_message or "Pre-arm checks are not confirmed healthy")
            raise RuntimeError(reason)

        mode_change_requested = False

        # Request GUIDED mode if necessary.
        if self.flight_mode != 'GUIDED':
            self.request_flight_mode('GUIDED')
            mode_change_requested = True

        # Standard arm command. No force-arm parameter.
        self.connection.mav.command_long_send(
            self.connection.target_system,
            self.connection.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1.0,  # Arm
            0.0,  # Normal arming; do not force
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        )

        if mode_change_requested:
            return ("GUIDED mode requested and ARM command transmitted;" "awaiting vehicle confirmation.")

        return "ARM command transmitted; awaiting vehicle confirmation."

    def request_takeoff(self, target_altitude_m):
        """Request vertical takeoff in GUIDED mode."""

        target_altitude_m = float(target_altitude_m)

        if not math.isfinite(target_altitude_m) or target_altitude_m <= 0:
            raise ValueError("Takeoff altitude must be positive and finite")

        if not self.connected:
            raise RuntimeError("MAVLink vehicle is disconnected")

        if not self.armed:
            raise RuntimeError("Cannot take off: vehicle is not armed")

        if self.flight_mode != 'GUIDED':
            raise RuntimeError(
                f"Cannot take off: expected GUIDED, got {self.flight_mode}")

        # Require fresh local-position telemetry.
        if self.last_local_position_time is None or time.monotonic() - self.last_local_position_time > 1.0:
            raise RuntimeError("Local position telemetry is unavailable or stale")

        # Send MAV_CMD_NAV_TAKEOFF over the existing MAVLink connection.
        self.connection.mav.command_long_send(
            self.connection.target_system,
            self.connection.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,
            0.0,                   # Minimum pitch
            0.0,                   # Unused
            0.0,                   # Unused
            float('nan'),          # No explicit yaw request
            0.0,                   # Latitude: current location
            0.0,                   # Longitude: current location
            target_altitude_m,     # Target altitude in metres
        )

        return (
            f"Takeoff command transmitted; "
            f"target altitude: {target_altitude_m:.2f} m"
        )

    def close(self):
        self.connected = False
        self.connection.close()
