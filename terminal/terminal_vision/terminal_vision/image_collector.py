import os
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_srvs.srv import Trigger


class ImageCollector(Node):
    def __init__(self):
        super().__init__('image_collector')

        self.declare_parameter('image_topic', 'camera/image_raw/compressed')
        self.declare_parameter('capture_fps', 2.0)
        self.declare_parameter('save_base_dir', os.path.expanduser('~/ws_drone_total/captured_images'))
        self.declare_parameter('session_prefix', 'session')

        self.image_topic = str(self.get_parameter('image_topic').value)
        self.capture_fps = float(self.get_parameter('capture_fps').value)
        self.save_base_dir = str(self.get_parameter('save_base_dir').value)
        self.session_prefix = str(self.get_parameter('session_prefix').value)

        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.save_directory = os.path.join(
            self.save_base_dir, f'{self.session_prefix}_{timestamp}')
        os.makedirs(self.save_directory, exist_ok=True)

        self.is_capturing = False
        self.latest_jpeg = None

        self.subscription = self.create_subscription(
            CompressedImage,
            self.image_topic,
            self.image_callback,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

        self.start_service = self.create_service(
            Trigger, 'start_capture', self.start_capture_callback)

        self.stop_service = self.create_service(
            Trigger, 'stop_capture', self.stop_capture_callback)

        capture_period = 1.0 / self.capture_fps if self.capture_fps > 0.0 else 0.5
        self.timer = self.create_timer(capture_period, self.capture_timer_callback)

        self.get_logger().info(
            f'ImageCollector ready (topic={self.image_topic}, '
            f'fps={self.capture_fps}, dir={self.save_directory})')

    def image_callback(self, msg: CompressedImage):
        self.latest_jpeg = msg.data

    def start_capture_callback(self, request, response):
        if not self.is_capturing:
            self.is_capturing = True
            response.success = True
            response.message = 'Started capturing images'
            self.get_logger().info('Started capturing')
        else:
            response.success = True
            response.message = 'Already capturing'
            self.get_logger().warn('Already capturing')
        return response

    def stop_capture_callback(self, request, response):
        if self.is_capturing:
            self.is_capturing = False
            response.success = True
            response.message = 'Stopped capturing images'
            self.get_logger().info('Stopped capturing')
        else:
            response.success = True
            response.message = 'Not currently capturing'
            self.get_logger().warn('Not capturing')
        return response

    def capture_timer_callback(self):
        if not self.is_capturing:
            return

        if self.latest_jpeg is None:
            self.get_logger().warning('No frame available to save', throttle_duration_sec=5.0)
            return

        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        filename = f'image_{timestamp}.jpg'
        filepath = os.path.join(self.save_directory, filename)

        try:
            with open(filepath, 'wb') as f:
                f.write(self.latest_jpeg)
            self.get_logger().info(f'Saved: {filename}')
        except Exception as e:
            self.get_logger().error(f'Failed to save image: {e}')

    def destroy_node(self):
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ImageCollector()
        rclpy.spin(node)
    except Exception as exc:
        if node is not None:
            node.get_logger().error(f'Image collector stopped: {exc}')
        else:
            print(f'Image collector failed to start: {exc}')
        raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
