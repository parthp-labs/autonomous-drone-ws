import cv2

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class CameraDriver(Node):
    def __init__(self):
        super().__init__('camera_driver')

        # Configurable camera parameters
        self.declare_parameter('camera_index', 0)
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

        # Open USB camera
        self.cap = cv2.VideoCapture(camera_index, cv2.CAP_V4L2)

        if not self.cap.isOpened():
            raise RuntimeError(f'Unable to open camera index {camera_index}')

        # Configure camera resolution
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)

        self.bridge = CvBridge()

        # Image publisher
        self.image_publisher = self.create_publisher(
            Image, '/camera/image_raw', qos_profile_sensor_data)

        # Capture timer
        self.timer = self.create_timer(1.0 / fps, self.publish_image)

        actual_width = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_height = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))

        self.get_logger().info(
            f'Camera started: {actual_width}x{actual_height}')

        self.get_logger().info(
            f'Publishing images on /camera/image_raw at 'f'{fps} FPS (target)')

    def publish_image(self):
        success, frame = self.cap.read()

        if not success:
            self.get_logger().warning('Failed to capture camera frame')
            return

        # Convert OpenCV image to ROS Image message
        image_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')

        image_msg.header.stamp = (self.get_clock().now().to_msg())

        image_msg.header.frame_id = self.frame_id
        self.image_publisher.publish(image_msg)

    def destroy_node(self):
        if hasattr(self, 'cap') and self.cap.isOpened():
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
