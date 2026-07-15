"""ROS 2 node that records compressed camera frames for pickup review."""

from collections import deque
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage

from mission_replay.session import ReplaySession, local_time_iso


class MissionReplayRecorder(Node):
    """Record compressed frames as raw JPEG files with a timestamp index."""

    def __init__(self):
        super().__init__("mission_replay_recorder")
        self.declare_parameter("image_topic", "camera/image_raw/compressed")
        self.declare_parameter(
            "annotated_image_topic", "vision/image_annotated/compressed"
        )
        self.declare_parameter("save_base_dir", "~/drone_replay_data")
        self.declare_parameter("raw_queue_size", 30)
        self.declare_parameter("annotated_queue_size", 15)

        image_topic = self.get_parameter("image_topic").value
        annotated_image_topic = self.get_parameter("annotated_image_topic").value
        save_base_dir = self.get_parameter("save_base_dir").value
        self._raw_queue_size = max(1, int(self.get_parameter("raw_queue_size").value))
        self._annotated_queue_size = max(
            1, int(self.get_parameter("annotated_queue_size").value)
        )
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._subscription = self.create_subscription(
            CompressedImage, image_topic, self._on_image, qos
        )
        self._annotated_subscription = self.create_subscription(
            CompressedImage, annotated_image_topic, self._on_annotated_image, qos
        )
        self._session = ReplaySession(
            save_base_dir=save_base_dir,
            image_topic=self._subscription.topic_name,
            annotated_image_topic=self._annotated_subscription.topic_name,
        )
        self._raw_queue = deque()
        self._annotated_queue = deque()
        self._queue_condition = threading.Condition()
        self._writer_running = True
        self._prefer_raw = True
        self._stats = {
            "raw_received_count": 0,
            "raw_saved_count": 0,
            "raw_dropped_count": 0,
            "annotated_received_count": 0,
            "annotated_saved_count": 0,
            "annotated_dropped_count": 0,
        }
        self._writer_thread = threading.Thread(
            target=self._writer_loop,
            name="mission_replay_writer",
            daemon=True,
        )
        self._writer_thread.start()
        self._metrics_timer = self.create_timer(5.0, self._log_metrics)
        self.get_logger().info(
            f"Recording {self._subscription.topic_name} and "
            f"{self._annotated_subscription.topic_name} to {self._session.session_dir}; "
            f"queue sizes raw={self._raw_queue_size}, "
            f"annotated={self._annotated_queue_size}"
        )

    def _on_image(self, message):
        self._enqueue(
            stream="raw",
            jpeg_data=message.data,
            ros_sec=message.header.stamp.sec,
            ros_nanosec=message.header.stamp.nanosec,
        )

    def _on_annotated_image(self, message):
        self._enqueue(
            stream="annotated",
            jpeg_data=message.data,
            ros_sec=message.header.stamp.sec,
            ros_nanosec=message.header.stamp.nanosec,
        )

    def _enqueue(self, stream, jpeg_data, ros_sec, ros_nanosec):
        frame = (bytes(jpeg_data), ros_sec, ros_nanosec, local_time_iso())
        with self._queue_condition:
            queue = self._raw_queue if stream == "raw" else self._annotated_queue
            max_size = (
                self._raw_queue_size
                if stream == "raw"
                else self._annotated_queue_size
            )
            self._stats[f"{stream}_received_count"] += 1
            if len(queue) >= max_size:
                queue.popleft()
                self._stats[f"{stream}_dropped_count"] += 1
            queue.append(frame)
            self._queue_condition.notify()

    def _writer_loop(self):
        while True:
            with self._queue_condition:
                self._queue_condition.wait_for(
                    lambda: (
                        not self._writer_running
                        or self._raw_queue
                        or self._annotated_queue
                    )
                )
                if (
                    not self._writer_running
                    and not self._raw_queue
                    and not self._annotated_queue
                ):
                    return
                stream, frame = self._pop_next_frame()

            jpeg_data, ros_sec, ros_nanosec, received_at = frame
            try:
                if stream == "raw":
                    self._session.write_frame(
                        jpeg_data, ros_sec, ros_nanosec, received_at
                    )
                else:
                    self._session.write_annotated_frame(
                        jpeg_data, ros_sec, ros_nanosec, received_at
                    )
                with self._queue_condition:
                    self._stats[f"{stream}_saved_count"] += 1
            except OSError as error:
                self.get_logger().error(f"Failed to save {stream} replay frame: {error}")

    def _pop_next_frame(self):
        if self._raw_queue and self._annotated_queue:
            stream = "raw" if self._prefer_raw else "annotated"
            self._prefer_raw = not self._prefer_raw
        elif self._raw_queue:
            stream = "raw"
        else:
            stream = "annotated"
        queue = self._raw_queue if stream == "raw" else self._annotated_queue
        return stream, queue.popleft()

    def _snapshot_stats(self):
        with self._queue_condition:
            return {
                **self._stats,
                "raw_queue_length": len(self._raw_queue),
                "annotated_queue_length": len(self._annotated_queue),
            }

    def _log_metrics(self):
        stats = self._snapshot_stats()
        self.get_logger().info(
            "Replay metrics: "
            f"raw received={stats['raw_received_count']} "
            f"saved={stats['raw_saved_count']} "
            f"dropped={stats['raw_dropped_count']} "
            f"queued={stats['raw_queue_length']}; "
            f"annotated received={stats['annotated_received_count']} "
            f"saved={stats['annotated_saved_count']} "
            f"dropped={stats['annotated_dropped_count']} "
            f"queued={stats['annotated_queue_length']}"
        )

    def destroy_node(self):
        if hasattr(self, "_writer_thread"):
            with self._queue_condition:
                self._writer_running = False
                self._queue_condition.notify_all()
            self._writer_thread.join()
        if hasattr(self, "_session"):
            self._session.close(recording_stats=self._snapshot_stats())
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MissionReplayRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
