import csv
import json

from mission_replay.session import ReplaySession


def test_session_preserves_jpeg_bytes_and_timestamps(tmp_path):
    jpeg_data = b"\xff\xd8raw-jpeg-payload\xff\xd9"
    annotated_jpeg_data = b"\xff\xd8annotated-jpeg-payload\xff\xd9"
    session = ReplaySession(
        tmp_path,
        "/a/camera/image_raw/compressed",
        "/a/vision/image_annotated/compressed",
    )
    session.write_frame(jpeg_data, 123, 456, "2026-05-30T12:34:56+08:00")
    session.write_annotated_frame(
        annotated_jpeg_data, 124, 789, "2026-05-30T12:34:57+08:00"
    )
    session.close("2026-05-30T12:35:00+08:00")

    assert (session.session_dir / "frames/frame_000001.jpg").read_bytes() == jpeg_data
    assert (
        session.session_dir / "annotated_frames/frame_000001.jpg"
    ).read_bytes() == annotated_jpeg_data
    with (session.session_dir / "frames.csv").open(newline="", encoding="utf-8") as csv_file:
        rows = list(csv.DictReader(csv_file))
    assert rows == [{
        "frame_number": "1",
        "filename": "frames/frame_000001.jpg",
        "ros_sec": "123",
        "ros_nanosec": "456",
        "received_local_time": "2026-05-30T12:34:56+08:00",
    }]
    with (session.session_dir / "annotated_frames.csv").open(
        newline="", encoding="utf-8"
    ) as csv_file:
        annotated_rows = list(csv.DictReader(csv_file))
    assert annotated_rows[0]["ros_sec"] == "124"
    assert annotated_rows[0]["ros_nanosec"] == "789"

    metadata = json.loads((session.session_dir / "metadata.json").read_text())
    assert metadata["image_topic"] == "/a/camera/image_raw/compressed"
    assert metadata["annotated_image_topic"] == "/a/vision/image_annotated/compressed"
    assert metadata["frame_count"] == 1
    assert metadata["annotated_frame_count"] == 1
    assert metadata["ended_at"] == "2026-05-30T12:35:00+08:00"
