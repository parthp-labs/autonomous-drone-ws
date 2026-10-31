import math
import time
from pymavlink import mavutil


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

    def close(self):
        self.connected = False
        self.connection.close()
