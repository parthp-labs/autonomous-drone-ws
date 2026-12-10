import cv2
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from drone_common.subsystem_status import SubsystemStatusPublisher
from drone_interfaces.msg import SubsystemStatus
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class CameraDriver(Node):
    def __init__(self):
        super().__init__('camera_driver')

        self.status = SubsystemStatusPublisher(self, "camera")

        # Starting camera
        self.camera_initialized = False
        self.cap = None
        self.frame_failure_count = 0
        self.max_frame_failures = 5

        self.status.publish(SubsystemStatus.STARTING,
                            "Camera driver is initializing")

        # Configurable camera parameters
        self.declare_parameter('camera_index', 2)
        self.declare_parameter('image_width', 640)
        self.declare_parameter('image_height', 480)
        self.declare_parameter('fps', 30.0)
        self.declare_parameter('frame_id', 'camera_optical_frame')

        camera_index = self.get_parameter('camera_index').value

        width = self.get_parameter('image_width').value
        height = self.get_parameter('image_height').value
        fps = self.get_parameter('fps').value

        self.frame_id = self.get_parameter('frame_id').value

        if fps <= 0:
            raise ValueError('FPS must be greater than zero')

        # Store camera configuration
        self.camera_index = int(camera_index)
        self.image_width = int(width)
        self.image_height = int(height)

        self.bridge = CvBridge()

        # Image publisher
        self.image_publisher = self.create_publisher(
            Image,
            '/camera/image_raw',
            qos_profile_sensor_data,
        )

        # Capture timer
        self.timer = self.create_timer(1.0 / fps, self.publish_image,)

        # Retry camera initialization every 2 seconds
        self.reconnect_timer = self.create_timer(2.0, self.try_open_camera)

        # Attempt initial connection
        self.try_open_camera()

    def try_open_camera(self):
        # Avoid reopening an already working camera.
        if self.cap is not None and self.cap.isOpened():
            return

        self.camera_index = self.get_parameter("camera_index").value
        self.get_logger().info(
            f'Attempting to open camera index {self.camera_index}')

        camera = cv2.VideoCapture(self.camera_index, cv2.CAP_V4L2,)
        if not camera.isOpened():
            camera.release()
            self.cap = None

            self.status.publish(
                SubsystemStatus.FAILED, f'Unable to open camera index {self.camera_index}')

            self.get_logger().error('Camera initialization failed. Retrying in 2 seconds.')
            return

        camera.set(cv2.CAP_PROP_FRAME_WIDTH, self.image_width)
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, self.image_height)

        self.cap = camera
        self.camera_initialized = False
        self.frame_failure_count = 0
        self.status.publish(
            SubsystemStatus.STARTING, 'Camera opened; waiting for first valid frame')

        self.get_logger().info('Camera device opened. Waiting for first valid frame.')

    def publish_image(self):
        if self.cap is None or not self.cap.isOpened():
            return

        success, frame = self.cap.read()

        if not success or frame is None or frame.size == 0:
            self.frame_failure_count += 1

            if self.frame_failure_count >= self.max_frame_failures:
                self.get_logger().error('Camera capture repeatedly failed. Reconnecting.')

                self.cap.release()
                self.cap = None
                self.camera_initialized = False
                self.frame_failure_count = 0

                self.status.publish(
                    SubsystemStatus.FAILED, 'Camera capture failed; attempting reconnection')

            return

        # Reset failure counter after a valid frame.
        self.frame_failure_count = 0

        # First valid frame confirms initialization.
        if not self.camera_initialized:
            self.camera_initialized = True
            self.status.publish(SubsystemStatus.INITIALIZED,'Camera opened and first valid frame captured')
            self.status.publish(SubsystemStatus.WORKING, 'Camera is capturing frames')
            self.get_logger().info('Camera initialization completed successfully.')

        image_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')

        image_msg.header.stamp = self.get_clock().now().to_msg()
        image_msg.header.frame_id = self.frame_id
        self.image_publisher.publish(image_msg)

    def destroy_node(self):
        if self.cap is not None and self.cap.isOpened():
            self.cap.release()

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = CameraDriver()
        rclpy.spin(node)
    except (KeyboardInterrupt, RuntimeError, ValueError) as error:
        if not isinstance(error, KeyboardInterrupt):
            print(f'Camera driver error: {error}')
    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
