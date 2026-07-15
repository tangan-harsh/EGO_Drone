import csv

import cv2
import numpy as np

from mission_replay.export_mp4 import export_mp4, infer_fps


def test_export_mp4_uses_csv_order_and_inferred_fps(tmp_path):
    frames_dir = tmp_path / "frames"
    frames_dir.mkdir()
    colors = [(0, 0, 255), (0, 255, 0), (255, 0, 0)]
    with (tmp_path / "frames.csv").open("w", newline="", encoding="utf-8") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow([
            "frame_number",
            "filename",
            "ros_sec",
            "ros_nanosec",
            "received_local_time",
        ])
        for index, color in enumerate(colors, start=1):
            filename = f"frames/frame_{index:06d}.jpg"
            cv2.imwrite(str(tmp_path / filename), np.full((32, 48, 3), color, np.uint8))
            writer.writerow([index, filename, 10, (index - 1) * 100_000_000, "local"])

    output_path, fps, frame_count = export_mp4(tmp_path)
    assert output_path.exists()
    assert abs(fps - 10.0) < 1e-6
    assert frame_count == 3

    capture = cv2.VideoCapture(str(output_path))
    decoded_colors = []
    while True:
        ok, frame = capture.read()
        if not ok:
            break
        decoded_colors.append(tuple(int(value) for value in frame.mean(axis=(0, 1))))
    capture.release()
    assert len(decoded_colors) == 3
    assert decoded_colors[0][2] > 200
    assert decoded_colors[1][1] > 200
    assert decoded_colors[2][0] > 200


def test_infer_fps_defaults_when_timestamps_do_not_advance():
    assert infer_fps([("one.jpg", 1.0)]) == 30.0


def test_export_annotated_mp4_uses_separate_index(tmp_path):
    frames_dir = tmp_path / "annotated_frames"
    frames_dir.mkdir()
    filename = "annotated_frames/frame_000001.jpg"
    cv2.imwrite(str(tmp_path / filename), np.full((32, 48, 3), (0, 255, 0), np.uint8))
    with (tmp_path / "annotated_frames.csv").open(
        "w", newline="", encoding="utf-8"
    ) as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow([
            "frame_number",
            "filename",
            "ros_sec",
            "ros_nanosec",
            "received_local_time",
        ])
        writer.writerow([1, filename, 10, 0, "local"])

    output_path, _, frame_count = export_mp4(tmp_path, stream="annotated")
    assert output_path.name == "pickup_review_annotated.mp4"
    assert output_path.exists()
    assert frame_count == 1
