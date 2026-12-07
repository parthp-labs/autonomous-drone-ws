import json
import socket


class UdpTelemetrySender:

    def __init__(
        self,
        destination_ip='255.255.255.255',
        destination_port=5005
    ):
        self.destination = (
            destination_ip,
            destination_port
        )

        self.socket = socket.socket(
            socket.AF_INET,
            socket.SOCK_DGRAM
        )

        # Allow UDP broadcast transmission.
        self.socket.setsockopt(
            socket.SOL_SOCKET,
            socket.SO_BROADCAST,
            1
        )

        # Bind to an available local UDP port.
        # The GCS server will send commands back to this port.
        self.socket.bind(('0.0.0.0', 0))

        # Non-blocking reception.
        self.socket.setblocking(False)

    def send(self, message: dict):
        """Serialize a dictionary and transmit it as JSON."""

        payload = json.dumps(
            message,
            separators=(',', ':'),
            allow_nan=False
        ).encode('utf-8')

        return self.socket.sendto(
            payload,
            self.destination
        )

    def send_to(self, message: dict, destination: tuple):
        """Send a JSON message to a specific UDP endpoint."""

        payload = json.dumps(
            message,
            separators=(',', ':'),
            allow_nan=False
        ).encode('utf-8')

        return self.socket.sendto(payload, destination)

    def receive(self):
        """Receive one UDP datagram without blocking."""

        try:
            return self.socket.recvfrom(65535)

        except BlockingIOError:
            return None

    def close(self):
        self.socket.close()
