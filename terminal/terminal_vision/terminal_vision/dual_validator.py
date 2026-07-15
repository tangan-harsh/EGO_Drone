import os

import ament_index_python.packages

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from std_msgs.msg import Int8
from drone_task_interfaces.msg import VisionDetectResult


class DualValidator(Node):
    def __init__(self):
        super().__init__('dual_validator')

        self.declare_parameter('goods_location_yaml', 'config/goods_location.yaml')
        self.declare_parameter('qr_match_timeout', 5.0)

        goods_yaml = str(self.get_parameter('goods_location_yaml').value)
        self.qr_match_timeout = float(self.get_parameter('qr_match_timeout').value)

        pkg_share = ament_index_python.packages.get_package_share_directory('terminal_vision')
        yaml_path = os.path.join(pkg_share, goods_yaml)
        self.goods_db = self._load_goods_db(yaml_path)

        if self.goods_db:
            self.get_logger().info(f'Loaded {len(self.goods_db)} goods from {yaml_path}')
        else:
            self.get_logger().warn(f'No goods DB loaded from {yaml_path}')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.vision_result_sub = self.create_subscription(
            VisionDetectResult,
            'vision/result',
            self.vision_callback,
            qos,
        )

        self.verified_pub = self.create_publisher(
            Int8, 'dual_validator/verified', qos
        )

        self.timer = self.create_timer(0.2, self.validate_callback)

        self.latest_result = None
        self.last_vision_time = None
        self.has_vision = False

        self.get_logger().info(f'DualValidator ready. timeout={self.qr_match_timeout:.1f}s')

    def vision_callback(self, msg):
        self.latest_result = msg
        self.has_vision = True
        self.last_vision_time = self.get_clock().now()

    def validate_callback(self):
        if not self.has_vision:
            return

        elapsed = (self.get_clock().now() - self.last_vision_time).nanoseconds / 1e9
        if elapsed > self.qr_match_timeout:
            self.has_vision = False
            return

        msg = self.latest_result
        yolo_ok = msg.detected
        qr_ok = msg.qr_detected

        # Don't publish when nothing detected
        if not yolo_ok and not qr_ok:
            return

        # Determine output value: 1=YOLO only, 2=QR only, 3=both
        if qr_ok and yolo_ok:
            val = 3
        elif qr_ok:
            val = 2
        else:
            val = 1

        # If QR detected, validate against goods DB
        if qr_ok:
            if self.goods_db:
                if msg.qr_data not in self.goods_db:
                    # QR found but not in DB → downgrade to YOLO-only if possible
                    if yolo_ok:
                        val = 1
                    else:
                        return
            # else: no goods DB → any QR is valid

        verified = Int8()
        verified.data = val
        self.verified_pub.publish(verified)
        if val >= 2:
            self.get_logger().info(
                f'Dual validated: val={val} QR={msg.qr_data}',
                throttle_duration_sec=2.0,
            )

    def _load_goods_db(self, yaml_path):
        db = {}
        try:
            with open(yaml_path, 'r') as f:
                content = f.read()
        except FileNotFoundError:
            return db

        pos = content.find('goods:')
        if pos == -1:
            return db
        content = content[pos + 6:]

        current_id = None
        for line in content.split('\n'):
            stripped = line.strip()
            if not stripped:
                continue
            if stripped.startswith('"'):
                end = stripped.find('"', 1)
                if end != -1:
                    current_id = stripped[1:end]
            elif stripped.startswith('name:'):
                pass  # Just need the ID key and its presence
            elif stripped.startswith('yolo_class_id:'):
                pass
            elif stripped.startswith('pickup_height_cm:') or stripped.startswith('place_height_cm:'):
                if current_id:
                    db[current_id] = True

        # Re-parse to properly capture all IDs even without height fields
        db.clear()
        for line in content.split('\n'):
            stripped = line.strip()
            if stripped.startswith('"'):
                end = stripped.find('"', 1)
                if end != -1:
                    current_id = stripped[1:end]
                    db[current_id] = True

        return db


def main(args=None):
    rclpy.init(args=args)
    node = DualValidator()
    try:
        rclpy.spin(node)
    except Exception as exc:
        node.get_logger().error(f'DualValidator stopped: {exc}')
        raise
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
