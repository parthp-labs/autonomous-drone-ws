import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

import cv2
import rclpy

from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from drone_common.subsystem_status import SubsystemStatusPublisher
from drone_interfaces.msg import SubsystemStatus


class FrameBuffer:
    """Thread-safe storage for the latest JPEG frame."""

    def __init__(self):
        self.condition = threading.Condition()
        self.sequence = 0
        self.jpeg_frame = None

    def update(self, jpeg_frame):
        with self.condition:
            self.jpeg_frame = jpeg_frame
            self.sequence += 1
            self.condition.notify_all()

    def get_latest(self, last_sequence, timeout=2.0):
        with self.condition:
            self.condition.wait_for(
                lambda: self.sequence > last_sequence, timeout=timeout)
            return self.sequence, self.jpeg_frame

class MJPEGRequestHandler(BaseHTTPRequestHandler):

    def do_GET(self):
        path = urlsplit(self.path).path

        if path == '/':
            body = (
                b'NIDAR Camera Stream Server\n'b'Open /stream to view the camera.\n')

            self.send_response(200)
            self.send_header('Content-Type', 'text/plain')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        elif path == '/stream':
            self.stream_camera()

        else:
            self.send_error(404, 'Endpoint not found')

    def stream_camera(self):
        self.send_response(200)
        self.send_header(
            'Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Cache-Control', 'no-cache, no-store')
        self.send_header('Connection', 'close')
        self.end_headers()

        last_sequence = 0
        frame_buffer = self.server.frame_buffer

        try:
            while True:
                sequence, jpeg_frame = frame_buffer.get_latest(
                    last_sequence, timeout=2.0)

                if jpeg_frame is None or sequence == last_sequence:
                    continue

                self.wfile.write(b'--frame\r\n')
                self.wfile.write(b'Content-Type: image/jpeg\r\n')
                self.wfile.write(
                    f'Content-Length: {len(jpeg_frame)}\r\n\r\n'.encode('ascii'))
                self.wfile.write(jpeg_frame)
                self.wfile.write(b'\r\n')
                self.wfile.flush()
                if not self.server.stream_working:
                    self.server.stream_working = True

                    self.server.status.publish(SubsystemStatus.WORKING,"Camera stream is actively serving frames")

                last_sequence = sequence

        except (BrokenPipeError, ConnectionResetError, OSError):
            # Receiving application disconnected.
            pass

    def log_message(self, format, *args):
        pass


class MJPEGHTTPServer(ThreadingHTTPServer):

    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address, frame_buffer):
        self.frame_buffer = frame_buffer
        super().__init__(address, MJPEGRequestHandler)


class CameraStreamer(Node):

    def __init__(self):
        super().__init__('camera_streamer')

        self.status = SubsystemStatusPublisher(self, "camera_streamer")
        self.stream_initialized = False
        self.stream_working = False
        
        self.stream_working = False
        self.stream_status_timer = self.create_timer(0.5, self.check_stream_status)

        self.declare_parameter('image_topic', '/camera/image_raw')

        self.declare_parameter('http_host', '0.0.0.0')
        self.declare_parameter('http_port', 8080)
        self.declare_parameter('jpeg_quality', 80)

        image_topic = self.get_parameter('image_topic').value
        http_host = self.get_parameter('http_host').value
        http_port = self.get_parameter('http_port').value
        jpeg_quality = self.get_parameter('jpeg_quality').value

        # Parameter validation
        if not 1 <= http_port <= 65535:
            raise ValueError('HTTP port must be between 1 and 65535')

        if not 1 <= jpeg_quality <= 100:
            raise ValueError('JPEG quality must be between 1 and 100')

        self.jpeg_quality = int(jpeg_quality)

        self.bridge = CvBridge()
        self.frame_buffer = FrameBuffer()

        # Start HTTP server.
        self.http_server = MJPEGHTTPServer(
            (http_host, http_port), self.frame_buffer)

        self.http_thread = threading.Thread(
            target=self.http_server.serve_forever, daemon=True)

        self.http_thread.start()

        # Subscribe to the existing camera driver.
        self.image_subscriber = self.create_subscription(
            Image,
            image_topic,
            self.image_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info(
            f'Camera streamer started. 'f'Subscribed to {image_topic}')
        self.get_logger().info(f'MJPEG server listening on port {http_port}')

        self.get_logger().info(
            f'Camera URL: http://<COMPUTER_IP>:{http_port}/stream')

    def image_callback(self, msg: Image):
        """Convert ROS image into JPEG and update the frame buffer."""

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

            success, encoded_frame = cv2.imencode(
                '.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])

            if not success:
                self.get_logger().warning('JPEG encoding failed')
                return

            self.frame_buffer.update(encoded_frame.tobytes())

            # First successful frame confirms initialization.
            if not self.stream_initialized:
                self.stream_initialized = True

                self.status.publish(
                    SubsystemStatus.INITIALIZED, "HTTP server ready and first camera frame encoded",)
                self.get_logger().info('Camera streamer initialization completed successfully.')
        except Exception as error:
            self.get_logger().error(f'Camera frame processing failed: {error}')

    def check_stream_status(self):
        if self.stream_initialized and not self.stream_working:
            self.stream_working = True

            self.status.publish(SubsystemStatus.WORKING,"Camera streamer is operational and processing frames")
            
def main(args=None):
    rclpy.init(args=args)

    node = None

    try:
        node = CameraStreamer()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if node is not None:
            node.http_server.shutdown()
            node.http_server.server_close()
            node.http_thread.join(timeout=2.0)
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
