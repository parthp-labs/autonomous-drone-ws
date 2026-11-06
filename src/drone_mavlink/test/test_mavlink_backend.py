from unittest.mock import MagicMock

import pytest
from pymavlink import mavutil

from drone_mavlink.mavlink_backend import MavlinkBackend


def make_backend():
    """Create a backend without opening a real MAVLink connection."""
    backend = MavlinkBackend.__new__(MavlinkBackend)
    backend.connection = MagicMock()
    backend.connection.target_system = 1
    backend.connection.target_component = 1
    backend.connected = True
    backend.armed = True
    backend.flight_mode = "GUIDED"
    return backend


def test_velocity_setpoint_message():
    backend = make_backend()

    backend.send_velocity_setpoint(1.0, 2.0, -0.5, 0.3)

    sender = backend.connection.mav.set_position_target_local_ned_send
    sender.assert_called_once()

    args = sender.call_args.args

    assert args[1] == 1  # Target system
    assert args[2] == 1  # Target component
    assert args[3] == mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED
    assert args[4] == 0x05C7

    assert args[8:11] == (1.0, 2.0, -0.5)  # Velocity
    assert args[15] == 0.3  # Yaw rate


@pytest.mark.parametrize(
    ("connected", "armed", "mode", "error"),
    [
        (False, True, "GUIDED", "disconnected"),
        (True, False, "GUIDED", "armed"),
        (True, True, "LOITER", "GUIDED"),
    ],
)
def test_velocity_setpoint_safety_guards(
    connected, armed, mode, error
):
    backend = make_backend()
    backend.connected = connected
    backend.armed = armed
    backend.flight_mode = mode

    with pytest.raises(RuntimeError, match=error):
        backend.send_velocity_setpoint(1.0, 0.0, 0.0, 0.0)

    backend.connection.mav.set_position_target_local_ned_send.assert_not_called()


def test_request_brake_mode():
    backend = make_backend()

    backend.request_flight_mode("BRAKE")

    backend.connection.set_mode_apm.assert_called_once_with("BRAKE")


def test_request_mode_rejects_disconnected_vehicle():
    backend = make_backend()
    backend.connected = False

    with pytest.raises(RuntimeError, match="disconnected"):
        backend.request_flight_mode("BRAKE")

    backend.connection.set_mode_apm.assert_not_called()


def test_request_mode_rejects_unsupported_mode():
    backend = make_backend()

    with pytest.raises(ValueError, match="Unsupported"):
        backend.request_flight_mode("NOT_A_MODE")

    backend.connection.set_mode_apm.assert_not_called()
