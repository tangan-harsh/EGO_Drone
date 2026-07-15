import cv2
import numpy as np
import openvino as ov
import os
import threading
import time

import ament_index_python.packages

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import CompressedImage
from drone_task_interfaces.msg import VisionDetectResult
from cv_bridge import CvBridge

COCO_CLASSES = [
    "box", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat",
    "traffic light", "fire hydrant", "stop sign", "parking meter", "bench",
    "bird", "cat", "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe",
    "backpack", "umbrella", "handbag", "tie", "suitcase",
    "frisbee", "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove",
    "skateboard", "surfboard", "tennis racket",
    "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl",
    "banana", "apple", "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza",
    "donut", "cake",
    "chair", "couch", "potted plant", "bed", "dining table", "toilet",
    "tv", "laptop", "mouse", "remote", "keyboard", "cell phone",
    "microwave", "oven", "toaster", "sink", "refrigerator",
    "book", "clock", "vase", "scissors", "teddy bear", "hair drier", "toothbrush",
]


def letterbox(img, new_shape, color=(114, 114, 114)):
    shape = img.shape[:2]
    r = min(new_shape[0] / shape[0], new_shape[1] / shape[1])
    new_unpad = (int(round(shape[1] * r)), int(round(shape[0] * r)))
    dw, dh = new_shape[1] - new_unpad[0], new_shape[0] - new_unpad[1]
    dw, dh = dw // 2, dh // 2
    img = cv2.resize(img, new_unpad, interpolation=cv2.INTER_LINEAR)
    top, bottom = dh, new_shape[0] - new_unpad[1] - dh
    left, right = dw, new_shape[1] - new_unpad[0] - dw
    img = cv2.copyMakeBorder(img, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color)
    return img, (r, dw, dh)


def preprocess(img, input_size):
    img, (ratio, dw, dh) = letterbox(img, input_size)
    img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
    img = img.astype(np.float32) / 255.0
    img = img.transpose(2, 0, 1)
    img = np.expand_dims(img, axis=0)
    return img, ratio, dw, dh


def postprocess(output, ratio, dw, dh, conf_threshold):
    detections = []
    for pred in output[0]:
        x1, y1, x2, y2, conf, cls = pred
        if conf < conf_threshold:
            continue
        x1 = (x1 - dw) / ratio
        y1 = (y1 - dh) / ratio
        x2 = (x2 - dw) / ratio
        y2 = (y2 - dh) / ratio
        detections.append((x1, y1, x2, y2, conf, int(cls)))
    return detections


def draw_overlay(frame, detections, qr_data, qr_corners, matched, fps):
    for x1, y1, x2, y2, conf, cls in detections:
        x1, y1, x2, y2 = map(int, [x1, y1, x2, y2])
        cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
        label = f"{COCO_CLASSES[cls]} {conf:.2f}"
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        cv2.rectangle(frame, (x1, y1 - th - 4), (x1 + tw, y1), (0, 255, 0), -1)
        cv2.putText(frame, label, (x1, y1 - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)

    if qr_corners and len(qr_corners) == 4:
        pts = np.array(qr_corners, dtype=np.int32)
        cv2.polylines(frame, [pts], True, (0, 255, 255), 2)
        if qr_data:
            cx = int(sum(p[0] for p in qr_corners) / 4)
            cy = int(min(p[1] for p in qr_corners)) - 10
            cv2.putText(frame, qr_data, (cx - 40, cy),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

    cv2.putText(frame, f"FPS: {fps:.1f}", (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)

    status_parts = []
    if detections:
        status_parts.append("YOLO")
    if qr_data:
        status_parts.append("QR")
    if matched:
        status_parts.append("MATCHED")
    status = " | ".join(status_parts) if status_parts else "SEARCHING..."
    color = (0, 255, 0) if matched else (0, 165, 255)
    cv2.putText(frame, status, (10, frame.shape[0] - 12),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)


class VisionServer(Node):

    def __init__(self):
        super().__init__('vision_server')

        self.declare_parameter('model_dir', 'best_openvino_model')
        self.declare_parameter('device', 'CPU')
        self.declare_parameter('conf_threshold', 0.3)
        self.declare_parameter('input_width', 640)
        self.declare_parameter('input_height', 640)
        self.declare_parameter('enable_qr', True)
        self.declare_parameter('show_display', False)
        self.declare_parameter('publish_annotated', False)
        self.declare_parameter('process_hz', 15.0)
        self.declare_parameter('annotated_jpeg_quality', 80)

        model_dir = str(self.get_parameter('model_dir').value)
        device = str(self.get_parameter('device').value)
        self.conf_threshold = float(self.get_parameter('conf_threshold').value)
        self.input_size = (
            int(self.get_parameter('input_height').value),
            int(self.get_parameter('input_width').value),
        )
        self.enable_qr = bool(self.get_parameter('enable_qr').value)
        self.show_display = bool(self.get_parameter('show_display').value)
        self.publish_annotated = bool(self.get_parameter('publish_annotated').value)
        self.process_hz = float(self.get_parameter('process_hz').value)
        self.annotated_jpeg_quality = int(
            self.get_parameter('annotated_jpeg_quality').value
        )

        pkg_share = ament_index_python.packages.get_package_share_directory('terminal_vision')
        model_path = os.path.join(pkg_share, 'model', model_dir, 'best.xml')

        self.get_logger().info(f'Loading YOLO model from: {model_path}')
        core = ov.Core()
        compiled_model = core.compile_model(model_path, device)
        self.infer_request = compiled_model.create_infer_request()
        self.get_logger().info(f'YOLO model loaded on {device}')

        self.bridge = CvBridge()
        self.qr_detector = cv2.QRCodeDetector()

        image_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        result_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.declare_parameter('camera_image_topic', 'camera/image_raw/compressed')

        self.image_sub = self.create_subscription(
            CompressedImage,
            self.get_parameter('camera_image_topic').get_parameter_value().string_value,
            self.image_callback,
            image_qos,
        )

        self.vision_result_pub = self.create_publisher(
            VisionDetectResult, 'vision/result', result_qos
        )
        self.annotated_image_pub = self.create_publisher(
            CompressedImage, 'vision/image_annotated/compressed', image_qos
        )

        self.latest_header = None
        self.latest_jpeg = None
        self.frame_lock = threading.Lock()
        self.processing = False

        self.fps_times = []
        self.received_count = 0
        self.processed_count = 0
        self.annotated_published_count = 0

        process_period = 1.0 / self.process_hz if self.process_hz > 0.0 else 0.1
        self.process_timer = self.create_timer(process_period, self.process_callback)
        self.metrics_timer = self.create_timer(5.0, self.log_metrics)

        self.get_logger().info(
            f'VisionServer ready. QR={self.enable_qr}, device={device}, '
            f'process_hz={self.process_hz:.1f}, display={self.show_display}, '
            f'annotated={self.publish_annotated}'
        )

    def image_callback(self, msg):
        """Fast DDS callback: only store the latest compressed frame."""
        self.received_count += 1
        with self.frame_lock:
            self.latest_header = msg.header
            self.latest_jpeg = bytes(msg.data)

    def process_callback(self):
        """Timer callback: runs YOLO + QR on the latest frame (offloaded from DDS callback)."""
        if self.processing:
            return

        with self.frame_lock:
            if self.latest_jpeg is None:
                return
            header = self.latest_header
            jpeg = self.latest_jpeg
            self.latest_jpeg = None

        self.processing = True
        self.processed_count += 1

        now = time.time()
        self.fps_times.append(now)
        if len(self.fps_times) > 30:
            self.fps_times = self.fps_times[-30:]

        try:
            np_arr = np.frombuffer(jpeg, np.uint8)
            frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
            if frame is None:
                self.get_logger().warn('Failed to decode image', throttle_duration_sec=2.0)
                return

            result = VisionDetectResult()
            result.header = header
            result.detected = False
            result.qr_detected = False

            # QR detect + decode (independent of YOLO)
            qr_data = ''
            qr_corners = []
            qr_center_x = 0.0
            qr_center_y = 0.0
            if self.enable_qr:
                qr_data, qr_corners = self._detect_qr(frame)
                if qr_data and len(qr_corners) == 4:
                    result.qr_detected = True
                    qr_center_x = sum(p[0] for p in qr_corners) / 4.0
                    qr_center_y = sum(p[1] for p in qr_corners) / 4.0
                    result.qr_data = qr_data

            # YOLO inference (always run, independent of QR)
            blob, ratio, dw, dh = preprocess(frame, self.input_size)
            self.infer_request.set_input_tensor(ov.Tensor(blob))
            self.infer_request.infer()
            output = self.infer_request.get_output_tensor().data
            detections = postprocess(output, ratio, dw, dh, self.conf_threshold)

            if detections:
                best = detections[0]
                x1, y1, x2, y2, conf, cls = best
                result.detected = True
                result.bbox_width = float(abs(x2 - x1))
                result.bbox_height = float(abs(y2 - y1))
                result.confidence = float(conf)
                result.class_id = int(cls)

            # Merged coordinates: QR priority → YOLO
            if result.qr_detected:
                result.bbox_center_x = float(qr_center_x)
                result.bbox_center_y = float(qr_center_y)
            elif result.detected:
                result.bbox_center_x = float((x1 + x2) / 2.0)
                result.bbox_center_y = float((y1 + y2) / 2.0)

            self.vision_result_pub.publish(result)

            if self.publish_annotated or self.show_display:
                fps = self._calc_fps()
                matched = bool(result.qr_data)
                disp = frame.copy()
                draw_overlay(disp, detections, qr_data, qr_corners, matched, fps)

                if self.publish_annotated:
                    encoded, annotated_jpeg = cv2.imencode(
                        '.jpg',
                        disp,
                        [cv2.IMWRITE_JPEG_QUALITY, self.annotated_jpeg_quality],
                    )

                    if encoded:
                        annotated = CompressedImage()
                        annotated.header = header
                        annotated.format = 'jpeg'
                        annotated.data = annotated_jpeg.tobytes()
                        self.annotated_image_pub.publish(annotated)
                        self.annotated_published_count += 1
                    else:
                        self.get_logger().warn(
                            'Failed to encode annotated image', throttle_duration_sec=2.0
                        )

                if self.show_display:
                    cv2.imshow('Drone Vision', disp)
                    cv2.waitKey(1)

        finally:
            self.processing = False

    def log_metrics(self):
        self.get_logger().info(
            f'Vision metrics: received={self.received_count}, '
            f'processed={self.processed_count}, '
            f'annotated_published={self.annotated_published_count}, '
            f'processing_fps={self._calc_fps():.1f}'
        )

    def _calc_fps(self):
        if len(self.fps_times) < 2:
            return 0.0
        return (len(self.fps_times) - 1) / (self.fps_times[-1] - self.fps_times[0])

    def _detect_qr(self, frame):
        found, points = self.qr_detector.detect(frame)
        if found and points is not None and len(points) > 0:
            try:
                data, _ = self.qr_detector.decode(frame, points)
            except cv2.error:
                return '', []
            if data:
                self.get_logger().info(f'QR detected: {data}', throttle_duration_sec=2.0)
                return data, points.reshape(-1, 2).tolist()
        return '', []

    def destroy_node(self):
        if self.show_display:
            cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = VisionServer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as exc:
        node.get_logger().error(f'VisionServer stopped: {exc}')
        raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
