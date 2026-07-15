"""Export a mission replay session to an MP4 file."""

import argparse
import csv
import statistics
from pathlib import Path

import cv2


DEFAULT_FPS = 30.0
STREAMS = {
    "raw": ("frames.csv", "pickup_review.mp4"),
    "annotated": ("annotated_frames.csv", "pickup_review_annotated.mp4"),
}


def load_frames(session_dir, stream="raw"):
    """Load frame paths and ROS timestamps in CSV order."""
    session_dir = Path(session_dir).expanduser()
    csv_path = session_dir / STREAMS[stream][0]
    with csv_path.open(newline="", encoding="utf-8") as csv_file:
        rows = list(csv.DictReader(csv_file))
    if not rows:
        raise ValueError(f"no frames listed in {csv_path}")

    frames = []
    for row in rows:
        timestamp = int(row["ros_sec"]) + int(row["ros_nanosec"]) / 1_000_000_000
        frames.append((session_dir / row["filename"], timestamp))
    return frames


def infer_fps(frames):
    """Infer FPS from the median positive interval between ROS timestamps."""
    intervals = [
        current[1] - previous[1]
        for previous, current in zip(frames, frames[1:])
        if current[1] > previous[1]
    ]
    if not intervals:
        return DEFAULT_FPS
    return 1.0 / statistics.median(intervals)


def export_mp4(session_dir, fps=None, stream="raw"):
    """Encode indexed JPEG frames as pickup_review.mp4 and return its path."""
    session_dir = Path(session_dir).expanduser()
    frames = load_frames(session_dir, stream=stream)
    output_path = session_dir / STREAMS[stream][1]
    export_fps = fps if fps is not None else infer_fps(frames)
    if export_fps <= 0:
        raise ValueError("fps must be greater than zero")

    first_image = cv2.imread(str(frames[0][0]))
    if first_image is None:
        raise ValueError(f"cannot read JPEG frame: {frames[0][0]}")
    height, width = first_image.shape[:2]
    writer = cv2.VideoWriter(
        str(output_path),
        cv2.VideoWriter_fourcc(*"mp4v"),
        export_fps,
        (width, height),
    )
    if not writer.isOpened():
        raise RuntimeError(f"cannot create MP4 file: {output_path}")

    try:
        for frame_path, _ in frames:
            image = cv2.imread(str(frame_path))
            if image is None:
                raise ValueError(f"cannot read JPEG frame: {frame_path}")
            if image.shape[:2] != (height, width):
                raise ValueError(f"frame resolution changed: {frame_path}")
            writer.write(image)
    finally:
        writer.release()
    return output_path, export_fps, len(frames)


def main():
    parser = argparse.ArgumentParser(
        description="Export JPEG frames from a mission replay session to MP4."
    )
    parser.add_argument("session_dir", help="session_YYYYMMDD_HHMMSS directory")
    parser.add_argument("--fps", type=float, help="override inferred frames per second")
    parser.add_argument(
        "--stream",
        choices=["both", *STREAMS],
        default="both",
        help="video stream to export (default: both)",
    )
    args = parser.parse_args()

    streams = STREAMS if args.stream == "both" else [args.stream]
    for stream in streams:
        csv_path = Path(args.session_dir).expanduser() / STREAMS[stream][0]
        if args.stream == "both" and not csv_path.exists():
            print(f"Skipped {stream} stream: {csv_path} does not exist")
            continue
        output_path, fps, frame_count = export_mp4(
            args.session_dir, fps=args.fps, stream=stream
        )
        print(
            f"Exported {stream} stream: {frame_count} frames at "
            f"{fps:.3f} FPS to {output_path}"
        )


if __name__ == "__main__":
    main()
