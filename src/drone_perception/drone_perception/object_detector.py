
import time

import cv2
import rclpy
from rclpy.node import Node


from drone_interfaces.msg import SubsystemStatus
from drone_common.subsystem_status import SubsystemStatusPublisher

from sensor_msgs.msg import Image
from vision_msgs.msg import (
    Detection2DArray, Detection2D, ObjectHypothesisWithPose,)

from cv_bridge import CvBridge
from ultralytics import YOLO

from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy, DurabilityPolicy


class ObjectDetector(Node):
    def __init__(self):
        super().__init__('object_detector')

        self.status = SubsystemStatusPublisher(self, "perception")

        self.model = None
        self.model_initialized = False
        self.perception_working = False  

        self.status.publish(
            SubsystemStatus.STARTING, "Perception subsystem is initializing")

        # Configurable parameters
        self.declare_parameter('model_path', 'yolo11n.pt')
        self.declare_parameter('confidence_threshold', 0.35)
        self.declare_parameter('image_size', 640)
        self.declare_parameter('device', 'cpu')
        self.declare_parameter('publish_debug_image', True)

        model_path = self.get_parameter('model_path').value
        self.confidence_threshold = float(
            self.get_parameter('confidence_threshold').value)
        self.image_size = int(self.get_parameter('image_size').value)
        self.device = self.get_parameter('device').value
        self.publish_debug_image = bool(
            self.get_parameter('publish_debug_image').value)

        if not 0.0 <= self.confidence_threshold <= 1.0:
            raise ValueError('Confidence threshold must be between 0 and 1')

        if self.image_size <= 0:
            raise ValueError('Image size must be greater than zero')

        self.bridge = CvBridge()

        # Track IDs already counted during this node's lifetime
        self.seen_track_ids = set()
        self.unique_person_count = 0

        # Load YOLO model
        self.get_logger().info(f'Loading YOLO model: {model_path}')

        try:
            self.model = YOLO(model_path)
            self.model_initialized = True

            self.status.publish(SubsystemStatus.INITIALIZED,
                                "YOLO model loaded successfully")

            self.get_logger().info('YOLO model loaded successfully')

        except Exception as error:
            self.model = None
            self.model_initialized = False

            self.status.publish(
                SubsystemStatus.FAILED, f"YOLO model initialization failed: {error}")

            self.get_logger().error(
                f'YOLO model initialization failed: {error}')

        # Camera subscription QoS:
        # Keep only the latest frame to reduce stale-frame processing.
        image_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                               reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)

        # Detection publisher QoS
        detection_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                                   reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)

        # Subscribers
        self.image_subscription = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            image_qos,
        )

        # Publishers
        self.detection_publisher = self.create_publisher(
            Detection2DArray,
            '/perception/detections',
            detection_qos,
        )

        self.debug_image_publisher = None

        if self.publish_debug_image:
            self.debug_image_publisher = self.create_publisher(
                Image,
                '/perception/debug_image',
                image_qos,
            )

        self.get_logger().info('Object detector initialized and waiting for camera images')

    def image_callback(self, msg):
        if self.model is None:
            return

        start_time = time.perf_counter()

       # Convert ROS image to OpenCV image
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as error:
            self.get_logger().error(f'Image conversion failed: {error}')
            return

        # Run YOLO detection and tracking
        try:
            results = self.model.track(
                source=frame,
                persist=True,
                tracker='bytetrack.yaml',
                conf=self.confidence_threshold,
                imgsz=self.image_size,
                device=self.device,
                verbose=False
            )
        except Exception as error:
            self.get_logger().error(f'YOLO inference failed: {error}')
            return

        result = results[0]
        
        if not self.perception_working:
            self.perception_working = True

            self.status.publish(SubsystemStatus.WORKING, "YOLO inference pipeline is operational")
            self.get_logger().info("Perception subsystem is now WORKING")

        # Prepare detection message
        detection_array = Detection2DArray()
        detection_array.header = msg.header

        if result.boxes is not None:
            for box in result.boxes:
                class_id = int(box.cls[0].item())
                class_name = str(self.model.names[class_id])

                # Only process person detections
                if class_name.lower() != 'person':
                    continue

                confidence = float(box.conf[0].item())

                # Obtain tracking ID
                track_id = None

                if box.id is not None:
                    track_id = int(box.id[0].item())

                    # Count each tracking ID only once
                    if track_id not in self.seen_track_ids:

                        self.seen_track_ids.add(track_id)
                        self.unique_person_count += 1

                        self.get_logger().info(
                            f'New person detected! '
                            f'ID: {track_id} | '
                            f'Total unique persons: '
                            f'{self.unique_person_count}'
                        )

                # Log every person detection
                self.get_logger().debug(
                    f'Person detected | '
                    f'ID: {track_id if track_id is not None else "untracked"} | '
                    f'Confidence: {confidence:.2f}'
                )

                # Extract bounding box coordinates
                x1, y1, x2, y2 = (float(value)
                                  for value in box.xyxy[0].tolist())

                center_x = (x1 + x2) / 2.0
                center_y = (y1 + y2) / 2.0

                width = x2 - x1
                height = y2 - y1

                # Create Detection2D message
                detection = Detection2D()
                detection.header = msg.header

                detection.id = (str(track_id) if track_id is not None else '')

                # Populate bounding box
                detection.bbox.center.position.x = center_x
                detection.bbox.center.position.y = center_y
                detection.bbox.center.theta = 0.0

                detection.bbox.size_x = width
                detection.bbox.size_y = height

                # Populate class and confidence
                hypothesis = ObjectHypothesisWithPose()
                hypothesis.hypothesis.class_id = class_name
                hypothesis.hypothesis.score = confidence

                detection.results.append(hypothesis)

                # Add current detection to the array
                detection_array.detections.append(detection)

                # Draw bounding box and tracking ID
                if self.publish_debug_image:
                    cv2.rectangle(frame, (int(x1), int(y1)),
                                  (int(x2), int(y2)), (0, 255, 0), 2)

                    if track_id is not None:
                        label = (
                            f'Person ID:{track_id} '
                            f'({confidence:.2f})'
                        )
                    else:
                        label = f'Person ({confidence:.2f})'

                    cv2.putText(frame, label, (int(x1), max(20, int(y1) - 10)),
                                cv2.FONT_HERSHEY_SIMPLEX,  0.5, (0, 255, 0),  2)

        # Publish detections on EVERY processed frame,
        # including empty arrays when no person is detected.
        self.detection_publisher.publish(detection_array)
        # Publish annotated image
        if self.debug_image_publisher is not None:
            try:
                debug_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
                debug_msg.header = msg.header
                self.debug_image_publisher.publish(debug_msg)
            except Exception as error:
                self.get_logger().error(
                    f'Debug image publishing failed: {error}')

        # Processing time
        elapsed_ms = (time.perf_counter() - start_time) * 1000.0

        self.get_logger().debug(
            f'Detections: {len(detection_array.detections)} | 'f'Unique persons: {self.unique_person_count} | 'f'Processing time: {elapsed_ms:.2f} ms')


def main(args=None):
    rclpy.init(args=args)

    node = None

    try:
        node = ObjectDetector()
        rclpy.spin(node)

    except (KeyboardInterrupt, RuntimeError, ValueError) as error:
        if not isinstance(error, KeyboardInterrupt):
            print(f'Object detector error: {error}')
    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
