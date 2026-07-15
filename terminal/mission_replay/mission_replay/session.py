"""Persistent storage for mission replay JPEG frames."""

import csv
import json
from datetime import datetime
from pathlib import Path


def local_time_iso():
    """Return the current local time with its UTC offset."""
    return datetime.now().astimezone().isoformat(timespec="microseconds")


class ReplaySession:
    """Write received compressed frames and their timestamps to one directory."""

    def __init__(
        self, save_base_dir, image_topic, annotated_image_topic=None, started_at=None
    ):
        self.started_at = started_at or local_time_iso()
        session_stamp = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S")
        self.session_dir = self._create_session_dir(save_base_dir, session_stamp)
        self.frames_dir = self.session_dir / "frames"
        self.frames_dir.mkdir()
        self.image_topic = image_topic
        self.annotated_image_topic = annotated_image_topic
        self.frame_count = 0
        self.annotated_frame_count = 0
        self.recording_stats = {}
        self._closed = False

        self._csv_file, self._csv_writer = self._open_index("frames.csv")
        self._annotated_csv_file = None
        self._annotated_csv_writer = None
        if annotated_image_topic:
            self.annotated_frames_dir = self.session_dir / "annotated_frames"
            self.annotated_frames_dir.mkdir()
            self._annotated_csv_file, self._annotated_csv_writer = self._open_index(
                "annotated_frames.csv"
            )
        self._write_metadata(ended_at=None)

    def _open_index(self, filename):
        csv_file = (self.session_dir / filename).open("w", newline="", encoding="utf-8")
        csv_writer = csv.writer(csv_file)
        csv_writer.writerow([
            "frame_number",
            "filename",
            "ros_sec",
            "ros_nanosec",
            "received_local_time",
        ])
        csv_file.flush()
        return csv_file, csv_writer

    @staticmethod
    def _create_session_dir(save_base_dir, session_stamp):
        base_dir = Path(save_base_dir).expanduser()
        base_dir.mkdir(parents=True, exist_ok=True)
        candidate = base_dir / f"session_{session_stamp}"
        suffix = 1
        while candidate.exists():
            candidate = base_dir / f"session_{session_stamp}_{suffix:02d}"
            suffix += 1
        candidate.mkdir()
        return candidate

    def write_frame(self, jpeg_data, ros_sec, ros_nanosec, received_at=None):
        """Persist one compressed frame without decoding or re-encoding it."""
        self.frame_count += 1
        return self._write_frame(
            jpeg_data=jpeg_data,
            ros_sec=ros_sec,
            ros_nanosec=ros_nanosec,
            received_at=received_at,
            frame_count=self.frame_count,
            directory="frames",
            csv_file=self._csv_file,
            csv_writer=self._csv_writer,
        )

    def write_annotated_frame(self, jpeg_data, ros_sec, ros_nanosec, received_at=None):
        """Persist one recognition-overlay JPEG frame."""
        if self._annotated_csv_file is None:
            raise RuntimeError("annotated frame storage is not configured")
        self.annotated_frame_count += 1
        return self._write_frame(
            jpeg_data=jpeg_data,
            ros_sec=ros_sec,
            ros_nanosec=ros_nanosec,
            received_at=received_at,
            frame_count=self.annotated_frame_count,
            directory="annotated_frames",
            csv_file=self._annotated_csv_file,
            csv_writer=self._annotated_csv_writer,
        )

    def _write_frame(
        self, jpeg_data, ros_sec, ros_nanosec, received_at, frame_count,
        directory, csv_file, csv_writer
    ):
        if self._closed:
            raise RuntimeError("cannot write to a closed replay session")

        relative_filename = f"{directory}/frame_{frame_count:06d}.jpg"
        frame_path = self.session_dir / relative_filename
        frame_path.write_bytes(bytes(jpeg_data))
        csv_writer.writerow([
            frame_count,
            relative_filename,
            int(ros_sec),
            int(ros_nanosec),
            received_at or local_time_iso(),
        ])
        csv_file.flush()
        return frame_path

    def close(self, ended_at=None, recording_stats=None):
        """Flush the index and finalize metadata. Safe to call more than once."""
        if self._closed:
            return
        if recording_stats is not None:
            self.recording_stats = dict(recording_stats)
        self._closed = True
        self._csv_file.flush()
        self._csv_file.close()
        if self._annotated_csv_file is not None:
            self._annotated_csv_file.flush()
            self._annotated_csv_file.close()
        self._write_metadata(ended_at=ended_at or local_time_iso())

    def _write_metadata(self, ended_at):
        metadata = {
            "image_topic": self.image_topic,
            "annotated_image_topic": self.annotated_image_topic,
            "started_at": self.started_at,
            "ended_at": ended_at,
            "frame_count": self.frame_count,
            "annotated_frame_count": self.annotated_frame_count,
            "session_dir": str(self.session_dir),
        }
        metadata.update(self.recording_stats)
        metadata_path = self.session_dir / "metadata.json"
        metadata_path.write_text(
            json.dumps(metadata, ensure_ascii=True, indent=2) + "\n",
            encoding="utf-8",
        )
